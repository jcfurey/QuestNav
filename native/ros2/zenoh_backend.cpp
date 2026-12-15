// Direct rmw_zenoh wire endpoint. Keep the graph, QoS, ROS CDR and message
// metadata together, following https://github.com/ros2/rmw_zenoh/blob/lyrical/docs/design.md
#include "zenoh_backend.h"
#include "clock_align.h"
#include "fast_backend.h"
#include "wire.hpp"
#include <fastcdr/FastBuffer.h>
#include <zenoh-pico.h>
#define XXH_INLINE_ALL
#include "xxhash.h"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <sys/socket.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>

#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error The rmw_zenoh attachment encoder requires a little-endian target
#endif

// The plugin owns a single client. Only the opening thread creates sockets.
static sockaddr_in local_address{};
extern "C" int qn_zenoh_connect(int fd, const sockaddr *remote, socklen_t size)
{
    timeval timeout{0, 150000};
    linger off{};
    if (bind(fd, reinterpret_cast<sockaddr *>(&local_address), sizeof(local_address)) ||
        setsockopt(fd, SOL_SOCKET, SO_LINGER, &off, sizeof(off)) ||
        setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) ||
        connect(fd, remote, size))
        return -1;
    timeout.tv_usec = 2000;
    return setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
}

namespace {
using eprosima::fastcdr::Cdr;
using eprosima::fastcdr::FastBuffer;
using std::string;

// All Pico handles start in the empty state. Declaration order keeps callback
// state alive until the reader task has joined, including partial startup.
template <class T> struct Owner {
    T value;
    Owner() { z_internal_null(&value); }
    Owner(const Owner &) = delete;
    Owner &operator=(const Owner &) = delete;
    void reset()
    {
        if (z_internal_check(value))
            z_drop(z_move(value));
    }
    ~Owner() { reset(); }
};

string interface_name()
{
    ifaddrs *list;
    if (getifaddrs(&list))
        return {};
    std::unique_ptr<ifaddrs, decltype(&freeifaddrs)> cleanup(list, freeifaddrs);
    for (auto *i = list; i; i = i->ifa_next) {
        if (i->ifa_addr && i->ifa_addr->sa_family == AF_INET &&
            reinterpret_cast<sockaddr_in *>(i->ifa_addr)->sin_addr.s_addr ==
                local_address.sin_addr.s_addr)
            return i->ifa_name;
    }
    return {};
}

string mangle(string name)
{
    std::replace(name.begin(), name.end(), '/', '%');
    return name;
}

struct Writer {
    Owner<z_owned_publisher_t> publisher;
    // Each writer owns its CDR storage. A clock trace can be much larger
    // than a pose and must never occupy its alignment padding.
    std::array<char, 16384> data{};
    // The Zenoh wire GID is always 16 bytes, including on Humble where
    // the in-process rmw_gid_t has more storage.
    std::array<uint8_t, 33> metadata{};
    int64_t sequence = 0;

    bool open(const z_loaned_session_t *session, const string &key, const string &token,
              bool reliable, bool express)
    {
        // rmw_zenoh derives the endpoint GID from the complete liveliness token.
        auto gid = XXH3_128bits(token.data(), token.size());
        metadata[16] = 16;
        memcpy(metadata.data() + 17, &gid.low64, 8);
        memcpy(metadata.data() + 25, &gid.high64, 8);
        z_publisher_options_t opts;
        z_publisher_options_default(&opts);
        // Let the router batch a burst of poses under backpressure. Forcing
        // every grip into a separate batch can exhaust its transmit queue.
        opts.is_express = express;
        opts.reliability = reliable ? Z_RELIABILITY_RELIABLE : Z_RELIABILITY_BEST_EFFORT;
        opts.congestion_control = Z_CONGESTION_CONTROL_DROP; // KEEP_LAST(1)
        z_view_keyexpr_t ke;
        return z_view_keyexpr_from_str(&ke, key.c_str()) == 0 &&
               z_declare_publisher(session, &publisher.value, z_loan(ke), &opts) == 0;
    }

    template <class Serialize> int put(Serialize serialize)
    {
        FastBuffer buffer(data.data(), data.size());
        Cdr cdr(buffer, Cdr::LITTLE_ENDIANNESS, eprosima::fastcdr::CdrVersion::XCDRv1);
        cdr.serialize_encapsulation();
        serialize(cdr);
        using namespace std::chrono;
        int64_t stamp = duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
        ++sequence;
        memcpy(metadata.data(), &sequence, 8);
        memcpy(metadata.data() + 8, &stamp, 8);
        // Normal (uncached) publishers encode both borrowed buffers synchronously.
        Owner<z_owned_bytes_t> payload, attachment;
        if (z_bytes_from_static_buf(&payload.value, reinterpret_cast<const uint8_t *>(data.data()),
                                    cdr.get_serialized_data_length()) ||
            z_bytes_from_static_buf(&attachment.value, metadata.data(), metadata.size()))
            return -1;
        z_publisher_put_options_t opts;
        z_publisher_put_options_default(&opts);
        opts.attachment = z_move(attachment.value);
        return z_publisher_put(z_loan(publisher.value), z_move(payload.value), &opts);
    }
};

struct Client {
    enum Endpoint { Odometry = 1, Control, Probe, Reply, LeftGrip, RightGrip, Headset, Tracking, EndpointCount };

    std::atomic<bool> disconnected{false};
    std::mutex mutex;
    string pending;
    string domain, prefix, node;
    bool humble = false;
    Owner<z_owned_session_t> session;
    Writer odometry, replies, poses[QN_POSE_COUNT], tracking;
    Owner<ze_owned_advanced_subscriber_t> control;
    Owner<z_owned_subscriber_t> probes;
    std::array<Owner<z_owned_liveliness_token_t>, EndpointCount> tokens;

    ~Client()
    {
        if (!z_internal_check(session.value))
            return;
        // Withdraw graph entries on a healthy link. Stop and flush the receive
        // task *before* dropping the history subscriber. After transport loss
        // Pico 1.10.2 can otherwise wait forever on a failed remote undeclare.
        for (auto i = tokens.rbegin(); i != tokens.rend(); ++i)
            i->reset();
        z_close(z_loan_mut(session.value), nullptr);
    }

    bool announce(size_t index, const string &token)
    {
        z_view_keyexpr_t ke;
        return z_view_keyexpr_from_str(&ke, token.c_str()) == 0 &&
               z_liveliness_declare_token(z_loan(session.value), &tokens[index].value, z_loan(ke),
                                          nullptr) == 0;
    }

    static void transport(z_loaned_transport_event_t *event, void *context)
    {
        if (z_transport_event_kind(event) == Z_SAMPLE_KIND_DELETE)
            static_cast<Client *>(context)->disconnected.store(true);
    }

    static void receive(z_loaned_sample_t *sample, void *context)
    {
        if (z_sample_kind(sample) != Z_SAMPLE_KIND_PUT)
            return;
        const auto *bytes = z_sample_payload(sample);
        const auto length = z_bytes_len(bytes);
        char input[4096];
        if (length < 9 || length > sizeof(input))
            return;
        auto reader = z_bytes_get_reader(bytes);
        if (z_bytes_reader_read(&reader, reinterpret_cast<uint8_t *>(input), length) != length)
            return;
        try {
            FastBuffer buffer(input, length);
            Cdr cdr(buffer);
            cdr.read_encapsulation();
            string text;
            cdr >> text;
            if (text.empty() || text.find('\0') != string::npos)
                return;
            if (!context) {
                qn_clock_received(text.c_str());
            } else {
                auto &client = *static_cast<Client *>(context);
                std::lock_guard<std::mutex> lock(client.mutex);
                client.pending = std::move(text);
            }
        } catch (...) {
            // Ignore malformed CDR on the receive thread.
        }
    }

    bool endpoint(Endpoint id, const string &topic, bool reliable)
    {
        Writer *writer = nullptr;
        const char *type = std_msgs_msg_dds__String__desc.m_typename;
        const char *hash = QN_STRING_RIHS;
        if (id == Odometry) {
            writer = &odometry;
            type = nav_msgs_msg_dds__Odometry__desc.m_typename;
            hash = QN_ODOM_RIHS;
        } else if (id >= LeftGrip && id <= Headset) {
            writer = &poses[id - LeftGrip];
            type = geometry_msgs_msg_dds__PoseStamped__desc.m_typename;
            hash = QN_POSE_RIHS;
        } else if (id == Reply) {
            writer = &replies;
        } else if (id == Tracking) {
            writer = &tracking;
        }
        string suffix = string("/") + type + "/" + (humble ? "TypeHashNotSupported" : hash);
        string key = domain + topic + suffix;
        // rmw_zenoh rebuilds the token before hashing it. Elide default QoS fields
        // exactly as the RMW does, including reliable, volatile and keep-last.
        string qos = string(reliable ? ":" : "2:") + (id == Control ? "1" : "") + ":,1:,:,:,,";
        string token = prefix + std::to_string(id) + (writer ? "/MP" : "/MS") + node + "/" +
                       mangle(topic) + suffix + "/" + qos;
        if (writer) {
            if (!writer->open(z_loan(session.value), key, token, reliable, id == Reply))
                return false;
        } else {
            z_view_keyexpr_t ke;
            if (z_view_keyexpr_from_str(&ke, key.c_str()) < 0)
                return false;
            z_owned_closure_sample_t callback;
            z_closure(&callback, receive, nullptr, id == Probe ? nullptr : this);
            if (id == Probe) {
                if (z_declare_subscriber(z_loan(session.value), &probes.value, z_loan(ke),
                                         z_move(callback), nullptr) < 0)
                    return false;
            } else {
                // Fetch the retained covariance even when the robot started first.
                ze_advanced_subscriber_options_t opts;
                ze_advanced_subscriber_options_default(&opts);
                ze_advanced_subscriber_history_options_default(&opts.history);
                opts.history.detect_late_publishers = true;
                opts.history.max_samples = 1;
                // Match rmw_zenoh's reliable transient-local reader. Heartbeats
                // trigger recovery of a missed final configuration change.
                ze_advanced_subscriber_recovery_options_default(&opts.recovery);
                ze_advanced_subscriber_last_sample_miss_detection_options_default(
                    &opts.recovery.last_sample_miss_detection);
                opts.subscriber_detection = true;
                if (ze_declare_advanced_subscriber(z_loan(session.value), &control.value, z_loan(ke),
                                                   z_move(callback), &opts) < 0)
                    return false;
            }
        }
        return announce(id, token);
    }

    bool open(const string &locator, const string &topic, const string &ns, bool reliable)
    {
        // Pico 1.10.2 takes the subscriber and session mutexes in opposite
        // orders when a history reply arrives during subscriber declaration.
        // Start the background receiver after declaring the control reader.
        z_open_options_t options;
        z_open_options_default(&options);
        options.auto_start_read_task = false;
        Owner<z_owned_config_t> config;
        if (z_config_default(&config.value) ||
            zp_config_insert(z_loan_mut(config.value), Z_CONFIG_MODE_KEY, "client") ||
            zp_config_insert(z_loan_mut(config.value), Z_CONFIG_CONNECT_KEY, locator.c_str()) ||
            z_open(&session.value, z_move(config.value), &options))
            return false;
        z_owned_closure_transport_event_t callback;
        z_closure(&callback, transport, nullptr, this);
        if (z_declare_background_transport_events_listener(z_loan(session.value), z_move(callback),
                                                           nullptr) < 0)
            return false;
        auto zid = z_info_zid(z_loan(session.value));
        Owner<z_owned_string_t> id;
        if (z_id_to_string(&zid, &id.value))
            return false;
        string name(z_string_data(z_loan(id.value)), z_string_len(z_loan(id.value)));
        prefix = "@ros2_lv/" + domain + "/" + name + "/0/";
        node = "/%/" + mangle("/" + ns) + "/questnav_headset";
        if (!announce(0, prefix + "0/NN" + node))
            return false;
        if (!topic.empty() &&
            (!endpoint(Odometry, topic, reliable) ||
             !endpoint(Control, topic + (topic.size() <= 235 ? "/covariance_config" : "/c"), true)))
            return false;
        return zp_start_read_task(z_loan_mut(session.value), nullptr) == 0;
    }
};
std::unique_ptr<Client> client;
} // namespace

int zenoh_open(int domain, const char *address, const char *topic, const char *ns,
               const char *router, int port, int udp, int reliable, int humble)
try {
    local_address.sin_family = AF_INET;
    if (inet_pton(AF_INET, address, &local_address.sin_addr) != 1)
        return -1;
    string locator = string(udp ? "udp/" : "tcp/") + router + ":" + std::to_string(port);
    if (udp) {
        auto name = interface_name();
        if (name.empty())
            return -1;
        locator += "#iface=" + name;
    }
    auto result = std::make_unique<Client>();
    result->domain = std::to_string(domain);
    result->humble = humble != 0;
    if (!result->open(locator, topic, ns, reliable != 0))
        return -1;
    client = std::move(result);
    return 0;
} catch (...) {
    return -1;
}

int zenoh_tracking_open(const char *topic)
try {
    return client->endpoint(Client::Tracking, topic, false) ? 0 : -1;
} catch (...) {
    return -1;
}

int zenoh_tracking_send(const char *text)
try {
    if (client->disconnected.load())
        return -1;
    return client->tracking.put([text](Cdr &cdr) { cdr << text; });
} catch (...) {
    return -1;
}

int zenoh_clock_open(const char *query, const char *reply)
try {
    return client->endpoint(Client::Reply, reply, false) &&
                   client->endpoint(Client::Probe, query, false) ? 0 : -1;
} catch (...) {
    return -1;
}

void zenoh_clock_send(const char *text)
try {
    client->replies.put([text](Cdr &cdr) { cdr << text; });
} catch (...) {
    // A missed probe is retried by the robot.
}

int zenoh_write(const nav_msgs_msg_dds__Odometry_ *message)
try {
    if (client->disconnected.load())
        return -1;
    return client->odometry.put([message](Cdr &cdr) { write_odometry(cdr, *message); });
} catch (...) {
    return -1;
}

int zenoh_pose_open(int index, const char *topic, int reliable)
try {
    auto id = static_cast<Client::Endpoint>(Client::LeftGrip + index);
    return client->endpoint(id, topic, reliable) ? 0 : -1;
} catch (...) {
    return -1;
}

int zenoh_write_pose(int index, const geometry_msgs_msg_dds__PoseStamped_ *message)
try {
    if (client->disconnected.load())
        return -1;
    return client->poses[index].put([message](Cdr &cdr) { write_pose_stamped(cdr, *message); });
} catch (...) {
    return -1;
}

int zenoh_take_control(char *out, int capacity)
{
    std::lock_guard<std::mutex> lock(client->mutex);
    if (client->pending.empty())
        return 0;
    bool fits = client->pending.size() < static_cast<size_t>(capacity);
    if (fits)
        memcpy(out, client->pending.c_str(), client->pending.size() + 1);
    client->pending.clear();
    return fits ? 1 : 0;
}

int zenoh_readers()
{
    if (client->disconnected.load() || z_session_is_closed(z_loan(client->session.value)))
        return -1;
    int count = 0;
    for (auto *writer : {&client->odometry, &client->poses[QN_HEADSET]}) {
        if (!z_internal_check(writer->publisher.value))
            continue;
        z_matching_status_t status{};
        if (z_publisher_get_matching_status(z_loan(writer->publisher.value), &status))
            return -1;
        count += status.matching;
    }
    return count;
}

void zenoh_close() { client.reset(); }
