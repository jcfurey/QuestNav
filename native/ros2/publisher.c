// QuestNav's Unity main thread owns one publisher and calls these functions serially.
#include "Odometry.h"
#include <arpa/inet.h>
#include <dds/dds.h>
#include <ifaddrs.h>
#include <math.h>
#include <net/if.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    double x, y, z, w;
} quat;
typedef struct {
    double seconds, x, y, z;
    quat q;
} pose_sample;
static dds_entity_t domain, writer;
static nav_msgs_msg_dds__Odometry_ msg;
static pose_sample previous;
static bool have_previous;
static int64_t clock_offset;
static double velocity_variance[6];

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
    if (domain > 0)
        dds_delete(domain);
    domain = writer = 0;
    have_previous = false;
}

int qn_open(int domain_id, const char *address, const char *topic, int reliable,
            const double *pose_variance, const double *twist_variance)
{
    struct in_addr ip;
    char config[512], topic_name[256];
    if (writer > 0 || domain_id < 0 || domain_id > 232 || inet_pton(AF_INET, address, &ip) != 1 ||
        topic[0] != '/' ||
        snprintf(topic_name, sizeof(topic_name), "rt%s", topic) >= (int)sizeof(topic_name))
        return DDS_RETCODE_BAD_PARAMETER;
    snprintf(config, sizeof(config),
             "<CycloneDDS><Domain><General><Interfaces>"
             "<NetworkInterface address='%s'/></Interfaces></General></Domain></CycloneDDS>",
             address);
    domain = dds_create_domain(domain_id, config);
    if (domain < 0)
        return domain;
    dds_entity_t p = dds_create_participant(domain_id, NULL, NULL);
    dds_entity_t t =
        p < 0 ? p : dds_create_topic(p, &nav_msgs_msg_dds__Odometry__desc, topic_name, NULL, NULL);
    dds_qos_t *qos = dds_create_qos();
    dds_qset_history(qos, DDS_HISTORY_KEEP_LAST, 1);
    dds_qset_reliability(qos, reliable ? DDS_RELIABILITY_RELIABLE : DDS_RELIABILITY_BEST_EFFORT,
                         DDS_MSECS(1));
    const char hash[] =
        "typehash=RIHS01_3cc97dc7fb7502f8714462c526d369e35b603cfc34d946e3f2eda2766dfec6e0;";
    dds_qset_userdata(qos, hash, sizeof(hash) - 1);
    writer = t < 0 ? t : dds_create_writer(p, t, qos, NULL);
    dds_delete_qos(qos);
    if (writer < 0) {
        int error = writer;
        qn_close();
        return error;
    }
    memset(&msg, 0, sizeof(msg));
    for (int i = 0; i < 6; i++) {
        msg.pose.covariance[i * 7] = pose_variance[i];
        velocity_variance[i] = twist_variance[i];
    }
    return 0;
}

int qn_readers(void)
{
    dds_publication_matched_status_t s;
    return writer > 0 && dds_get_publication_matched_status(writer, &s) == 0 ? (int)s.current_count
                                                                             : 0;
}

int qn_write(const char *parent, const char *child, const pose_sample *s, int new_segment)
{
    if (writer <= 0)
        return DDS_RETCODE_PRECONDITION_NOT_MET;
    const double dt = s->seconds - previous.seconds;
    if (!new_segment && have_previous && dt <= 0)
        return DDS_RETCODE_BAD_PARAMETER;
    const int64_t sample_ns = llround(s->seconds * 1e9);
    if (!have_previous || new_segment)
        clock_offset = dds_time() - sample_ns;
    const int64_t stamp = clock_offset + sample_ns;
    msg.header.stamp.sec = (int32_t)(stamp / DDS_NSECS_IN_SEC);
    msg.header.stamp.nanosec = (uint32_t)(stamp % DDS_NSECS_IN_SEC);
    msg.header.frame_id = (char *)parent;
    msg.child_frame_id = (char *)child;
    msg.pose.pose.position = (geometry_msgs_msg_dds__Point_){s->x, s->y, s->z};
    msg.pose.pose.orientation =
        (geometry_msgs_msg_dds__Quaternion_){s->q.x, s->q.y, s->q.z, s->q.w};
    const bool velocity_valid = have_previous && !new_segment && dt > 0 && dt < 0.25;
    memset(&msg.twist.twist, 0, sizeof(msg.twist.twist));
    if (velocity_valid) {
        quat delta = {s->x - previous.x, s->y - previous.y, s->z - previous.z, 0};
        quat body = multiply(multiply(conjugate(s->q), delta), s->q);
        msg.twist.twist.linear =
            (geometry_msgs_msg_dds__Vector3_){body.x / dt, body.y / dt, body.z / dt};
        quat r = multiply(conjugate(previous.q), s->q);
        double n = hypot(hypot(r.x, r.y), r.z);
        double scale = n > 0 ? copysign(2 * atan2(n, fabs(r.w)) / (n * dt), r.w) : 0;
        msg.twist.twist.angular =
            (geometry_msgs_msg_dds__Vector3_){r.x * scale, r.y * scale, r.z * scale};
    }
    for (int i = 0; i < 6; i++)
        msg.twist.covariance[i * 7] = velocity_valid ? velocity_variance[i] : 1e6;
    int result = dds_write(writer, &msg);
    if (result >= 0) {
        previous = *s;
        have_previous = true;
    }
    return result;
}
