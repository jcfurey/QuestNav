// Fast DDS wire endpoints for the shared headset odometry model.
#include "fast_backend.h"
#include "clock_align.h"
#include "wire.hpp"
#include <fastdds/dds/subscriber/DataReaderListener.hpp>
#include <cstring>
#include <fastcdr/Cdr.h>
#include <fastcdr/FastBuffer.h>
#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <fastdds/dds/publisher/DataWriter.hpp>
#include <fastdds/dds/publisher/Publisher.hpp>
#include <fastdds/dds/subscriber/DataReader.hpp>
#include <fastdds/dds/subscriber/Subscriber.hpp>
#include <fastdds/dds/topic/TypeSupport.hpp>
#include <fastdds/rtps/transport/UDPv4TransportDescriptor.hpp>
#include <fastdds/rtps/transport/TCPv4TransportDescriptor.hpp>
#include <fastdds/utils/IPLocator.hpp>
#include <string>

namespace
{
using namespace eprosima::fastdds::dds;
namespace rtps = eprosima::fastdds::rtps;
using eprosima::fastcdr::Cdr;
using eprosima::fastcdr::FastBuffer;
using Odom = nav_msgs_msg_dds__Odometry_;
using PoseStamped = geometry_msgs_msg_dds__PoseStamped_;

class WireType : public TopicDataType
{
  public:
    enum Kind { Odometry, Stamped, Text };

    explicit WireType(Kind kind) : kind_(kind)
    {
        if (kind == Text)
            set_name(std_msgs_msg_dds__String__desc.m_typename);
        else if (kind == Stamped)
            set_name(geometry_msgs_msg_dds__PoseStamped__desc.m_typename);
        else
            set_name(nav_msgs_msg_dds__Odometry__desc.m_typename);
        max_serialized_type_size = kind == Text ? 16384 : 1280;
    }
    bool serialize(const void *const data, rtps::SerializedPayload_t &payload,
                   DataRepresentationId_t representation) override
    {
        if (representation != XCDR_DATA_REPRESENTATION)
            return false;
        try {
            FastBuffer buffer(reinterpret_cast<char *>(payload.data), payload.max_size);
            Cdr cdr(buffer, Cdr::LITTLE_ENDIANNESS, eprosima::fastcdr::CdrVersion::XCDRv1);
            cdr.serialize_encapsulation();
            if (kind_ == Text) {
                cdr << *static_cast<const std::string *>(data);
            } else if (kind_ == Stamped) {
                write_pose_stamped(cdr, *static_cast<const PoseStamped *>(data));
            } else {
                write_odometry(cdr, *static_cast<const Odom *>(data));
            }
            payload.encapsulation = CDR_LE;
            payload.length = static_cast<uint32_t>(cdr.get_serialized_data_length());
            return true;
        } catch (const std::exception &) {
            return false;
        }
    }
    uint32_t calculate_serialized_size(const void *const data, DataRepresentationId_t) override
    {
        if (kind_ == Text)
            return 8 + static_cast<uint32_t>(static_cast<const std::string *>(data)->size()) + 1;
        if (kind_ == Stamped) {
            const auto &m = *static_cast<const PoseStamped *>(data);
            size_t end_parent = 12 + std::strlen(m.header.frame_id) + 1;
            return static_cast<uint32_t>(4 + ((end_parent + 7) & ~size_t(7)) + 7 * 8);
        }
        const auto &m = *static_cast<const Odom *>(data);
        size_t end_parent = 12 + std::strlen(m.header.frame_id) + 1;
        size_t end_child = ((end_parent + 3) & ~size_t(3)) + 4 + std::strlen(m.child_frame_id) + 1;
        return static_cast<uint32_t>(4 + ((end_child + 7) & ~size_t(7)) + 85 * 8);
    }
    bool deserialize(rtps::SerializedPayload_t &payload, void *data) override
    {
        if (kind_ != Text || payload.length > 4096)
            return false;
        try {
            FastBuffer buffer(reinterpret_cast<char *>(payload.data), payload.length);
            Cdr cdr(buffer);
            cdr.read_encapsulation();
            cdr >> *static_cast<std::string *>(data);
            return true;
        } catch (const std::exception &) {
            return false;
        }
    }
    void *create_data() override
    {
        if (kind_ == Text)
            return new std::string();
        if (kind_ == Stamped)
            return new PoseStamped{};
        return new Odom{};
    }
    void delete_data(void *data) override
    {
        if (kind_ == Text)
            delete static_cast<std::string *>(data);
        else if (kind_ == Stamped)
            delete static_cast<PoseStamped *>(data);
        else
            delete static_cast<Odom *>(data);
    }
    bool compute_key(rtps::SerializedPayload_t &, rtps::InstanceHandle_t &, bool) override
    {
        return false;
    }
    bool compute_key(const void *const, rtps::InstanceHandle_t &, bool) override { return false; }

  private:
    Kind kind_;
};

DomainParticipant *participant;
DataWriter *writer, *pose_writers[QN_POSE_COUNT];
DataReader *reader, *clock_reader;
DataWriter *clock_writer, *tracking_writer;
Publisher *publisher;
Subscriber *subscriber;

DataWriterQos pose_qos(int reliable, const char *hash)
{
    DataWriterQos wq;
    wq.reliability().kind = reliable ? RELIABLE_RELIABILITY_QOS : BEST_EFFORT_RELIABILITY_QOS;
    wq.reliability().max_blocking_time = {0, 1000000};
    wq.history().depth = 1;
    wq.representation().m_value = {XCDR_DATA_REPRESENTATION};
    wq.user_data().assign(hash, hash + std::strlen(hash));
    return wq;
}
} // namespace

int fast_open(int domain, const char *address, const char *topic, const char *control,
              const char *peer, int reliable, int tcp_port)
try
{
    DomainParticipantQos pq;
    pq.name("QuestNav");
    pq.transport().use_builtin_transports = false;
    if (tcp_port) {
        // Each robot process can connect to the same wired headset listener.
        auto tcp = std::make_shared<rtps::TCPv4TransportDescriptor>();
        tcp->interfaceWhiteList.emplace_back(address);
        tcp->add_listener_port(static_cast<uint16_t>(tcp_port));
        tcp->enable_tcp_nodelay = true;
        rtps::Locator_t locator;
        locator.kind = LOCATOR_KIND_TCPv4;
        rtps::IPLocator::setIPv4(locator, address);
        rtps::IPLocator::setPhysicalPort(locator, static_cast<uint16_t>(tcp_port));
        rtps::IPLocator::setLogicalPort(locator, static_cast<uint16_t>(tcp_port));
        pq.wire_protocol().builtin.metatrafficUnicastLocatorList.push_back(locator);
        pq.wire_protocol().default_unicast_locator_list.push_back(locator);
        pq.transport().user_transports.push_back(tcp);
    } else {
        auto udp = std::make_shared<rtps::UDPv4TransportDescriptor>();
        udp->interfaceWhiteList.emplace_back(address);
        if (*peer) {
            rtps::Locator_t locator;
            locator.kind = LOCATOR_KIND_UDPv4;
            rtps::IPLocator::setIPv4(locator, peer);
            pq.wire_protocol().builtin.initialPeersList.push_back(locator);
        }
        pq.transport().user_transports.push_back(udp);
    }
    participant = DomainParticipantFactory::get_instance()->create_participant(domain, pq);
    if (!participant)
        return -1;
    TypeSupport config(new WireType(WireType::Text));
    config.register_type(participant);
    publisher = participant->create_publisher(PUBLISHER_QOS_DEFAULT);
    subscriber = participant->create_subscriber(SUBSCRIBER_QOS_DEFAULT);
    if (!publisher || !subscriber) {
        fast_close();
        return -1;
    }
    if (!*topic)
        return 0;

    TypeSupport odom(new WireType(WireType::Odometry));
    odom.register_type(participant);
    auto *t = participant->create_topic(topic, odom.get_type_name(), TOPIC_QOS_DEFAULT);
    auto *c = participant->create_topic(control, config.get_type_name(), TOPIC_QOS_DEFAULT);
    DataReaderQos rq;
    rq.reliability().kind = RELIABLE_RELIABILITY_QOS;
    rq.durability().kind = TRANSIENT_LOCAL_DURABILITY_QOS;
    rq.history().depth = 1;
    constexpr char string_hash[] = QN_STRING_HASH;
    rq.user_data().assign(string_hash, string_hash + sizeof(string_hash) - 1);
    writer = t ? publisher->create_datawriter(t, pose_qos(reliable, QN_ODOM_HASH)) : nullptr;
    reader = c ? subscriber->create_datareader(c, rq) : nullptr;
    if (reader && writer)
        return 0;
    fast_close();
    return -1;
} catch (...) {
    fast_close();
    return -1;
}

void fast_close()
{
    if (participant) {
        participant->delete_contained_entities();
        DomainParticipantFactory::get_instance()->delete_participant(participant);
    }
    participant = nullptr;
    writer = nullptr;
    for (auto &pose : pose_writers)
        pose = nullptr;
    reader = clock_reader = nullptr;
    clock_writer = tracking_writer = nullptr;
    publisher = nullptr;
    subscriber = nullptr;
}

int fast_readers()
{
    int count = 0;
    for (auto *endpoint : {writer, pose_writers[QN_HEADSET]}) {
        PublicationMatchedStatus status;
        if (endpoint && endpoint->get_publication_matched_status(status) == RETCODE_OK)
            count += status.current_count;
    }
    return count;
}

int fast_write(const Odom *message) { return writer->write(message) == RETCODE_OK ? 0 : -1; }

int fast_pose_open(int index, const char *topic, int reliable)
try {
    TypeSupport pose(new WireType(WireType::Stamped));
    if (!participant->find_type(pose.get_type_name()) && pose.register_type(participant) != RETCODE_OK)
        return -1;
    auto *t = participant->create_topic(topic, pose.get_type_name(), TOPIC_QOS_DEFAULT);
    pose_writers[index] = t ? publisher->create_datawriter(t, pose_qos(reliable, QN_POSE_HASH))
                            : nullptr;
    return pose_writers[index] ? 0 : -1;
} catch (...) {
    return -1;
}

int fast_write_pose(int index, const PoseStamped *message)
{
    return pose_writers[index]->write(message) == RETCODE_OK ? 0 : -1;
}

static int take_string(DataReader *source, char *output, int capacity)
{
    std::string value;
    SampleInfo info;
    if (source->take_next_sample(&value, &info) != RETCODE_OK || !info.valid_data ||
        value.size() >= static_cast<size_t>(capacity))
        return 0;
    std::memcpy(output, value.c_str(), value.size() + 1);
    return 1;
}

int fast_take_control(char *out, int capacity) { return take_string(reader, out, capacity); }

namespace {
class ClockListener : public DataReaderListener
{
    void on_data_available(DataReader *source) override
    {
        char text[2048];
        if (take_string(source, text, sizeof(text)))
            qn_clock_received(text);
    }
};
ClockListener clock_listener;
} // namespace

int fast_tracking_open(const char *topic)
try {
    auto *t = participant->create_topic(topic, std_msgs_msg_dds__String__desc.m_typename,
                                        TOPIC_QOS_DEFAULT);
    tracking_writer = t ? publisher->create_datawriter(t, pose_qos(false, QN_STRING_HASH)) : nullptr;
    return tracking_writer ? 0 : -1;
} catch (...) {
    return -1;
}

int fast_tracking_send(const char *text)
try {
    const std::string value(text);
    return tracking_writer->write(&value) == RETCODE_OK ? 0 : -1;
} catch (...) {
    return -1;
}

int fast_clock_open(const char *query, const char *reply)
{
    const char *type = "std_msgs::msg::dds_::String_";
    auto *q = participant->create_topic(query, type, TOPIC_QOS_DEFAULT);
    auto *r = participant->create_topic(reply, type, TOPIC_QOS_DEFAULT);
    DataReaderQos rq;
    DataWriterQos wq;
    rq.reliability().kind = wq.reliability().kind = BEST_EFFORT_RELIABILITY_QOS;
    rq.history().depth = wq.history().depth = 1;
    wq.representation().m_value = {XCDR_DATA_REPRESENTATION};
    constexpr char hash[] = QN_STRING_HASH;
    rq.user_data().assign(hash, hash + sizeof(hash) - 1);
    wq.user_data().assign(hash, hash + sizeof(hash) - 1);
    clock_reader = q ? subscriber->create_datareader(q, rq, &clock_listener, StatusMask::data_available()) : nullptr;
    clock_writer = r ? publisher->create_datawriter(r, wq) : nullptr;
    return clock_reader && clock_writer ? 0 : -1;
}

int fast_clock_send(const char *text)
{
    const std::string value(text);
    return clock_writer->write(&value) == RETCODE_OK ? 0 : -1;
}
