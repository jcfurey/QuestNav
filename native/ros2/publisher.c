// QuestNav's Unity main thread owns one publisher and calls these functions serially.
#include "fast_backend.h"
#include "zenoh_backend.h"
#include "clock_align.h"
#include <arpa/inet.h>
#include <dds/dds.h>
#include <float.h>
#include <ifaddrs.h>
#include <math.h>
#include <net/if.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "publisher.h"

static dds_entity_t domain, writer, control_reader, pose_writers[QN_POSE_COUNT];
static bool publish_odometry;
static char odometry_topic[251], headset_topic[251];
static dds_entity_t participant, clock_reader, clock_writer, tracking_writer;
static bool tracking_open;
static bool using_fast, using_zenoh, opened, controllers_open, adaptive, have_velocity;
static char *parent_frame, *child_frame;
static double pose_floor[6], twist_floor[6], pose_extra[6], twist_extra[6];
static double default_pose[6], default_twist[6];
static int default_adaptive;
static quat previous_velocity[2];
static nav_msgs_msg_dds__Odometry_ msg;
static pose_sample previous;
static bool have_previous, interrupted;
static int64_t clock_offset, previous_ns;

static quat conjugate(quat q) { return (quat){-q.x, -q.y, -q.z, q.w}; }

static quat multiply(quat a, quat b)
{
    return (quat){a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                  a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                  a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
                  a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

int qn_wired_address(char *out, int capacity)
{
    struct ifaddrs *interfaces;
    if (getifaddrs(&interfaces) != 0)
        return 0;
    int best = 0;
    for (struct ifaddrs *i = interfaces; i; i = i->ifa_next) {
        if (!i->ifa_addr || i->ifa_addr->sa_family != AF_INET || !(i->ifa_flags & IFF_UP))
            continue;
        const char *name = i->ifa_name;
        int rank = !strncmp(name, "usb", 3) || !strncmp(name, "rndis", 5) ? 2
                   : !strncmp(name, "eth", 3) || !strncmp(name, "en", 2)  ? 1
                                                                          : 0;
        if (rank > best &&
            inet_ntop(AF_INET, &((struct sockaddr_in *)i->ifa_addr)->sin_addr, out, capacity))
            best = rank;
    }
    freeifaddrs(interfaces);
    return best != 0;
}

void qn_close(void)
{
    if (using_zenoh)
        zenoh_close();
    if (using_fast)
        fast_close();
    if (domain > 0)
        dds_delete(domain);
    qn_clock_close();
    participant = clock_reader = clock_writer = tracking_writer = 0;
    tracking_open = false;
    domain = writer = control_reader = 0;
    memset(pose_writers, 0, sizeof(pose_writers));
    publish_odometry = false;
    odometry_topic[0] = headset_topic[0] = 0;
    free(parent_frame);
    free(child_frame);
    parent_frame = child_frame = NULL;
    opened = controllers_open = using_fast = using_zenoh = false;
    have_previous = false;
}

int qn_set_model(int enabled, const double *pose, const double *twist)
{
    for (int i = 0; i < 6; i++)
        if (!isfinite(pose[i]) || pose[i] < 0 || !isfinite(twist[i]) || twist[i] < 0)
            return DDS_RETCODE_BAD_PARAMETER;
    adaptive = enabled != 0;
    memcpy(pose_floor, pose, sizeof(pose_floor));
    memcpy(twist_floor, twist, sizeof(twist_floor));
    have_velocity = false;
    memset(pose_extra, 0, sizeof(pose_extra));
    memset(twist_extra, 0, sizeof(twist_extra));
    return 0;
}

void qn_restore_model(void) { qn_set_model(default_adaptive, default_pose, default_twist); }

static bool valid_topic(const char *topic)
{
    return topic && topic[0] == '/' && topic[1] && strlen(topic) <= 250;
}

static int pose_open(int index, const char *topic, int reliable);

// All transports use a single connection, even when odometry is disabled.
static int finish_open(const char *topic, int odometry, const char *headset_pose, int reliable)
{
    opened = true;
    publish_odometry = odometry != 0;
    strcpy(odometry_topic, topic);
    if (headset_pose) {
        int result = pose_open(QN_HEADSET, headset_pose, reliable);
        if (result) {
            qn_close();
            return result;
        }
        strcpy(headset_topic, headset_pose);
    }
    return 0;
}

static int prepare(int domain_id, const char *address, const char *topic, const char *peer,
                   int adaptive_mode, const double *pose_variance, const double *twist_variance,
                   int odometry, const char *headset_pose)
{
    struct in_addr ip;
    if (opened || !address || !topic || !peer || !pose_variance || !twist_variance ||
        domain_id < 0 || domain_id > 232 || inet_pton(AF_INET, address, &ip) != 1 ||
        (peer[0] && inet_pton(AF_INET, peer, &ip) != 1) || !valid_topic(topic) ||
        (!odometry && !headset_pose) ||
        (headset_pose && (!valid_topic(headset_pose) || !strcmp(headset_pose, topic))) ||
        qn_set_model(adaptive_mode, pose_variance, twist_variance) < 0)
        return DDS_RETCODE_BAD_PARAMETER;
    default_adaptive = adaptive_mode;
    memcpy(default_pose, pose_variance, sizeof(default_pose));
    memcpy(default_twist, twist_variance, sizeof(default_twist));
    memset(&msg, 0, sizeof(msg));
    return 0;
}

int qn_open_zenoh(int domain_id, const char *address, const char *topic, const char *ns,
                  const char *router, int port, int udp, int reliable, int humble, int adaptive_mode,
                  const double *pose_variance, const double *twist_variance)
{
    return qn_open_zenoh_outputs(domain_id, address, topic, ns, router, port, udp, reliable,
                                 humble, adaptive_mode, pose_variance, twist_variance, 1, NULL);
}

int qn_open_zenoh_outputs(int domain_id, const char *address, const char *topic, const char *ns,
                          const char *router, int port, int udp, int reliable, int humble,
                          int adaptive_mode, const double *pose_variance, const double *twist_variance,
                          int odometry, const char *headset_pose)
{
    if (!ns || !router || !*router || port < 1 || port > 65535 ||
        prepare(domain_id, address, topic, router, adaptive_mode, pose_variance, twist_variance,
                odometry, headset_pose) < 0)
        return DDS_RETCODE_BAD_PARAMETER;
    int result = zenoh_open(domain_id, address, odometry ? topic : "", ns, router, port, udp,
                            reliable, humble);
    if (result)
        return result;
    using_zenoh = true;
    return finish_open(topic, odometry, headset_pose, reliable);
}

int qn_open(int domain_id, const char *address, const char *topic, const char *peer, int reliable,
            int fast, int adaptive_mode, const double *pose_variance, const double *twist_variance)
{
    // Preserve the original UDP ABI for older Unity scenes and external test tools.
    return qn_open_dds(domain_id, address, topic, peer, reliable, fast, 0, adaptive_mode,
                       pose_variance, twist_variance);
}

static dds_qos_t *pose_qos(int reliable, const char *hash)
{
    dds_qos_t *qos = dds_create_qos();
    dds_qset_history(qos, DDS_HISTORY_KEEP_LAST, 1);
    dds_qset_reliability(qos, reliable ? DDS_RELIABILITY_RELIABLE : DDS_RELIABILITY_BEST_EFFORT,
                         DDS_MSECS(1));
    dds_qset_userdata(qos, hash, strlen(hash));
    return qos;
}

int qn_open_dds(int domain_id, const char *address, const char *topic, const char *peer, int reliable,
                int fast, int tcp_port, int adaptive_mode, const double *pose_variance,
                const double *twist_variance)
{
    return qn_open_dds_outputs(domain_id, address, topic, peer, reliable, fast, tcp_port,
                               adaptive_mode, pose_variance, twist_variance, 1, NULL);
}

int qn_open_dds_outputs(int domain_id, const char *address, const char *topic, const char *peer,
                        int reliable, int fast, int tcp_port, int adaptive_mode,
                        const double *pose_variance, const double *twist_variance,
                        int odometry, const char *headset_pose)
{
    char config[512], topic_name[256], control_name[256];
    if (tcp_port < 0 || tcp_port > 65535 || (tcp_port && (!fast || (peer && *peer))) ||
        prepare(domain_id, address, topic, peer, adaptive_mode, pose_variance, twist_variance,
                odometry, headset_pose) < 0 ||
        snprintf(topic_name, sizeof(topic_name), "rt%s", topic) >= (int)sizeof(topic_name) ||
        snprintf(control_name, sizeof(control_name), "%s%s", topic_name,
                 strlen(topic) <= 235 ? "/covariance_config" : "/c") >= (int)sizeof(control_name))
        return DDS_RETCODE_BAD_PARAMETER;
    if (fast) {
        int result = fast_open(domain_id, address, odometry ? topic_name : "", control_name,
                               peer, reliable, tcp_port);
        if (result)
            return result;
        using_fast = true;
        return finish_open(topic, odometry, headset_pose, reliable);
    }
    snprintf(config, sizeof(config),
             "<CycloneDDS><Domain><General><Interfaces>"
             "<NetworkInterface address='%s'/></Interfaces></General>%s%s%s</Domain></CycloneDDS>",
             address, *peer ? "<Discovery><Peers><Peer Address='" : "", peer,
             *peer ? "'/></Peers></Discovery>" : "");
    domain = dds_create_domain(domain_id, config);
    if (domain < 0)
        return domain;
    dds_entity_t p = participant = dds_create_participant(domain_id, NULL, NULL);
    if (p < 0) {
        qn_close();
        return p;
    }
    if (!odometry)
        return finish_open(topic, odometry, headset_pose, reliable);
    dds_entity_t t = dds_create_topic(p, &nav_msgs_msg_dds__Odometry__desc, topic_name, NULL, NULL);
    dds_qos_t *qos = pose_qos(reliable, QN_ODOM_HASH);
    writer = t < 0 ? t : dds_create_writer(p, t, qos, NULL);
    dds_entity_t control =
        writer < 0 ? writer
                   : dds_create_topic(p, &std_msgs_msg_dds__String__desc, control_name, NULL, NULL);
    dds_qset_userdata(qos, QN_STRING_HASH, sizeof(QN_STRING_HASH) - 1);
    dds_qset_reliability(qos, DDS_RELIABILITY_RELIABLE, DDS_MSECS(100));
    dds_qset_durability(qos, DDS_DURABILITY_TRANSIENT_LOCAL);
    control_reader = control < 0 ? control : dds_create_reader(p, control, qos, NULL);
    dds_delete_qos(qos);
    if (control_reader < 0) {
        int error = control_reader;
        qn_close();
        return error;
    }
    return finish_open(topic, odometry, headset_pose, reliable);
}

static int pose_open(int index, const char *topic, int reliable)
{
    if (using_zenoh)
        return zenoh_pose_open(index, topic, reliable);
    char name[256];
    snprintf(name, sizeof(name), "rt%s", topic);
    if (using_fast)
        return fast_pose_open(index, name, reliable);

    dds_qos_t *qos = pose_qos(reliable, QN_POSE_HASH);
    dds_entity_t t = dds_create_topic(participant, &geometry_msgs_msg_dds__PoseStamped__desc,
                                      name, NULL, NULL);
    pose_writers[index] = t < 0 ? t : dds_create_writer(participant, t, qos, NULL);
    dds_delete_qos(qos);
    return pose_writers[index] < 0 ? pose_writers[index] : 0;
}

int qn_controllers_open(const char *left, const char *right, int reliable)
{
    if (!opened || controllers_open)
        return DDS_RETCODE_PRECONDITION_NOT_MET;
    if (!valid_topic(left) || !valid_topic(right) || !strcmp(left, right) ||
        !strcmp(left, odometry_topic) || !strcmp(right, odometry_topic) ||
        !strcmp(left, headset_topic) || !strcmp(right, headset_topic))
        return DDS_RETCODE_BAD_PARAMETER;

    int result = pose_open(QN_LEFT, left, reliable);
    if (!result)
        result = pose_open(QN_RIGHT, right, reliable);
    controllers_open = result == 0;
    if (result)
        qn_close();
    return result;
}

static int take_string(dds_entity_t reader, char *out, int capacity)
{
    void *sample = NULL;
    dds_sample_info_t info;
    if (dds_take(reader, &sample, &info, 1, 1) != 1)
        return 0;
    const char *value = info.valid_data ? ((std_msgs_msg_dds__String_ *)sample)->data : NULL;
    int ok = value && strlen(value) < (size_t)capacity;
    if (ok)
        strcpy(out, value);
    dds_return_loan(reader, &sample, 1);
    return ok;
}

int qn_take_control(char *out, int capacity)
{
    if (!opened || !publish_odometry || capacity < 1)
        return 0;
    if (using_zenoh)
        return zenoh_take_control(out, capacity);
    return using_fast ? fast_take_control(out, capacity) : take_string(control_reader, out, capacity);
}

int qn_tracking_open(void)
{
    if (!opened || tracking_open)
        return DDS_RETCODE_PRECONDITION_NOT_MET;
    char name[256];
    if (snprintf(name, sizeof(name), "rt%s%s", odometry_topic,
                 strlen(odometry_topic) > 235 ? "/s" : "/tracking_state") >= (int)sizeof(name))
        return DDS_RETCODE_BAD_PARAMETER;
    int result;
    if (using_zenoh) {
        result = zenoh_tracking_open(name + 2);
    } else if (using_fast) {
        result = fast_tracking_open(name);
    } else {
        dds_entity_t t = dds_create_topic(participant, &std_msgs_msg_dds__String__desc,
                                          name, NULL, NULL);
        dds_qos_t *qos = pose_qos(0, QN_STRING_HASH);
        tracking_writer = t < 0 ? t : dds_create_writer(participant, t, qos, NULL);
        dds_delete_qos(qos);
        result = tracking_writer < 0 ? tracking_writer : 0;
    }
    tracking_open = result == 0;
    return result;
}

int qn_tracking_send(const char *text)
{
    if (!tracking_open || !text || strlen(text) > 256)
        return DDS_RETCODE_BAD_PARAMETER;
    if (using_zenoh)
        return zenoh_tracking_send(text);
    if (using_fast)
        return fast_tracking_send(text);
    std_msgs_msg_dds__String_ sample = {(char *)text};
    return dds_write(tracking_writer, &sample);
}

static void clock_received(dds_entity_t reader, void *unused)
{
    (void)unused;
    char text[2048];
    if (take_string(reader, text, sizeof(text)))
        qn_clock_received(text);
}

int qn_clock_endpoints(const char *topic)
{
    if (!opened || !topic || strlen(topic) > 250)
        return -1;
    char q[256], r[256];
    int short_name = strlen(topic) > 235;
    snprintf(q, sizeof(q), "rt%s%s", topic, short_name ? "/q" : "/clock_request");
    snprintf(r, sizeof(r), "rt%s%s", topic, short_name ? "/r" : "/clock_reply");
    if (using_zenoh)
        return zenoh_clock_open(q + 2, r + 2);
    if (using_fast)
        return fast_clock_open(q, r);
    dds_entity_t qt = dds_create_topic(participant, &std_msgs_msg_dds__String__desc, q, NULL, NULL);
    dds_entity_t rt = dds_create_topic(participant, &std_msgs_msg_dds__String__desc, r, NULL, NULL);
    dds_qos_t *qos = dds_create_qos();
    dds_qset_history(qos, DDS_HISTORY_KEEP_LAST, 1);
    dds_qset_reliability(qos, DDS_RELIABILITY_BEST_EFFORT, DDS_MSECS(1));
    dds_qset_userdata(qos, QN_STRING_HASH, sizeof(QN_STRING_HASH) - 1);
    dds_listener_t *listener = dds_create_listener(NULL);
    dds_lset_data_available(listener, clock_received);
    clock_reader = qt < 0 ? qt : dds_create_reader(participant, qt, qos, listener);
    dds_delete_listener(listener);
    clock_writer = rt < 0 ? rt : dds_create_writer(participant, rt, qos, NULL);
    dds_delete_qos(qos);
    return clock_reader > 0 && clock_writer > 0 ? 0 : -1;
}

void qn_clock_send(const char *text)
{
    if (using_zenoh) {
        zenoh_clock_send(text);
    } else if (using_fast) {
        fast_clock_send(text);
    } else {
        std_msgs_msg_dds__String_ sample = {(char *)text};
        dds_write(clock_writer, &sample);
    }
}

static int matched(dds_entity_t endpoint)
{
    dds_publication_matched_status_t status;
    return endpoint > 0 && dds_get_publication_matched_status(endpoint, &status) == 0
               ? (int)status.current_count : 0;
}

int qn_readers(void)
{
    if (using_zenoh)
        return zenoh_readers();
    if (using_fast)
        return fast_readers();
    return matched(writer) + matched(pose_writers[QN_HEADSET]);
}

int qn_segment(const char *parent, const char *child)
{
    if (!opened || !parent || !child || !*parent || !*child)
        return DDS_RETCODE_BAD_PARAMETER;
    char *next_parent = strdup(parent), *next_child = strdup(child);
    if (!next_parent || !next_child) {
        free(next_parent);
        free(next_child);
        return DDS_RETCODE_OUT_OF_RESOURCES;
    }
    free(parent_frame);
    free(child_frame);
    msg.header.frame_id = parent_frame = next_parent;
    msg.child_frame_id = child_frame = next_child;
    have_previous = false;
    return 0;
}

static quat rotate(quat rotation, quat vector)
{
    return multiply(multiply(rotation, vector), conjugate(rotation));
}

// Compare successive finite-difference velocities in the same world axes,
// then express each residual in the frame used by the corresponding ROS field.
static void model_velocity(quat rotation, quat linear, quat angular, double dt)
{
    quat current[] = {linear, angular};
    double weight = -expm1(-dt / 0.25);
    for (int j = 0; j < 2; j++) {
        quat last = previous_velocity[j], now = current[j];
        if (have_velocity) {
            quat world = {now.x - last.x, now.y - last.y, now.z - last.z, 0};
            quat body = rotate(conjugate(rotation), world);
            double pose[] = {world.x * dt, world.y * dt, world.z * dt};
            double twist[] = {body.x, body.y, body.z};
            for (int k = 0; k < 3; k++) {
                int i = 3 * j + k;
                pose_extra[i] += weight * (pose[k] * pose[k] - pose_extra[i]);
                twist_extra[i] += weight * (twist[k] * twist[k] - twist_extra[i]);
            }
        }
        previous_velocity[j] = now;
    }
    have_velocity = true;
}

// Unity positions are floats. Bounding the native double inputs to the same
// range also keeps squared velocity residuals finite at nanosecond intervals.
static bool normalize_pose(const pose_sample *s, pose_sample *out)
{
    if (!s || !isfinite(s->seconds) || s->seconds < 0 || s->seconds >= (double)INT64_MAX / 1e9 ||
        !(fabs(s->x) <= FLT_MAX && fabs(s->y) <= FLT_MAX && fabs(s->z) <= FLT_MAX))
        return false;
    const quat q = s->q;
    const double norm2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (!(norm2 > .95 * .95 && norm2 < 1.05 * 1.05))
        return false;
    const double norm = sqrt(norm2);
    *out = *s;
    out->q = (quat){q.x / norm, q.y / norm, q.z / norm, q.w / norm};
    return true;
}

static geometry_msgs_msg_dds__Pose_ ros_pose(const pose_sample *s)
{
    return (geometry_msgs_msg_dds__Pose_){{s->x, s->y, s->z}, {s->q.x, s->q.y, s->q.z, s->q.w}};
}

static void update_odometry(const pose_sample *s, int64_t sample_ns)
{
    const double dt = (sample_ns - previous_ns) * 1e-9;
    const bool velocity_valid = have_previous && !interrupted && dt < 0.25;
    memset(&msg.twist.twist, 0, sizeof(msg.twist.twist));
    if (velocity_valid) {
        quat delta = {s->x - previous.x, s->y - previous.y, s->z - previous.z, 0};
        quat body = multiply(multiply(conjugate(s->q), delta), s->q);
        msg.twist.twist.linear =
            (geometry_msgs_msg_dds__Vector3_){body.x / dt, body.y / dt, body.z / dt};
        quat r = multiply(conjugate(previous.q), s->q);
        double n = hypot(hypot(r.x, r.y), r.z);
        double scale = copysign(n > 1e-12 ? 2 * atan2(n, fabs(r.w)) / (n * dt) : 2 / dt, r.w);
        msg.twist.twist.angular =
            (geometry_msgs_msg_dds__Vector3_){r.x * scale, r.y * scale, r.z * scale};
        if (adaptive) {
            quat linear = {delta.x / dt, delta.y / dt, delta.z / dt, 0};
            quat angular = {r.x * scale, r.y * scale, r.z * scale, 0};
            model_velocity(s->q, linear, rotate(s->q, angular), dt);
        }
    } else {
        have_velocity = false;
        memset(pose_extra, 0, sizeof(pose_extra));
        memset(twist_extra, 0, sizeof(twist_extra));
    }
    for (int i = 0; i < 6; i++) {
        msg.pose.covariance[i * 7] = pose_floor[i] + pose_extra[i];
        msg.twist.covariance[i * 7] = velocity_valid ? twist_floor[i] + twist_extra[i] : 1e6;
    }
}

static int prepare_frame(const pose_sample *input)
{
    if (!opened || !msg.header.frame_id)
        return DDS_RETCODE_PRECONDITION_NOT_MET;
    // Reject before qn_clock_stamp records the sample. Keep the last good
    // clock anchor, but never take a derivative across a rejected pose.
    pose_sample normalized;
    if (!normalize_pose(input, &normalized)) {
        interrupted = true;
        return DDS_RETCODE_BAD_PARAMETER;
    }
    const int64_t sample_ns = llround(input->seconds * 1e9);
    if (have_previous && sample_ns <= previous_ns) {
        interrupted = true;
        return DDS_RETCODE_BAD_PARAMETER;
    }
    const pose_sample *s = &normalized;
    int64_t stamp = qn_clock_stamp(sample_ns);
    if (stamp == 0)
        return 1;
    if (stamp < 0) {
        if (!have_previous)
            clock_offset = dds_time() - sample_ns;
        if (clock_offset >= ((int64_t)INT32_MAX + 1) * DDS_NSECS_IN_SEC - sample_ns) {
            interrupted = true;
            return DDS_RETCODE_BAD_PARAMETER;
        }
        stamp = clock_offset + sample_ns;
    }
    msg.header.stamp.sec = (int32_t)(stamp / DDS_NSECS_IN_SEC);
    msg.header.stamp.nanosec = (uint32_t)(stamp % DDS_NSECS_IN_SEC);
    msg.pose.pose = ros_pose(s);
    if (publish_odometry)
        update_odometry(s, sample_ns);
    // Even if a transport drops a sample, the next residual uses the last observed pose.
    previous = *s;
    previous_ns = sample_ns;
    interrupted = false;
    have_previous = true;
    return 0;
}

static int write_pose(int index, geometry_msgs_msg_dds__Pose_ pose)
{
    geometry_msgs_msg_dds__PoseStamped_ stamped = {msg.header, pose};
    if (using_zenoh)
        return zenoh_write_pose(index, &stamped);
    return using_fast ? fast_write_pose(index, &stamped) : dds_write(pose_writers[index], &stamped);
}

int qn_write(const pose_sample *input)
{
    return qn_write_frame(input, NULL, NULL, NULL);
}

int qn_write_frame(const pose_sample *head, const pose_sample *left, const pose_sample *right,
                   int *published)
{
    if (published)
        *published = 0;
    int result = prepare_frame(head);
    if (result)
        return result;

    // Once accepted, every enabled writer gets the same sample independently.
    if (publish_odometry)
        result = using_zenoh ? zenoh_write(&msg)
                 : using_fast ? fast_write(&msg) : dds_write(writer, &msg);
    if (*headset_topic) {
        int sent = write_pose(QN_HEADSET, msg.pose.pose);
        if (publish_odometry && (result == 0) != (sent == 0))
            result = QN_PARTIAL_HEADSET;
        else if (!result)
            result = sent;
    }
    if (controllers_open) {
        const pose_sample *grips[] = {left, right};
        for (int hand = QN_LEFT; hand <= QN_RIGHT; ++hand) {
            pose_sample pose;
            if (!normalize_pose(grips[hand], &pose) || pose.seconds != head->seconds)
                continue;
            if (!write_pose(hand, ros_pose(&pose)) && published)
                *published |= 1 << hand;
        }
    }
    return result;
}
