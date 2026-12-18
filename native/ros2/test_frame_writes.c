// Deterministic failure injection at the transport boundary. No sockets or ROS graph.
#include "publisher.h"
#include "fast_backend.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define CHECK(test) do { if (!(test)) { fprintf(stderr, "line %d: %s\n", __LINE__, #test); return 1; } } while (0)

enum { ODOM = QN_POSE_COUNT };
static int failed, attempts[QN_POSE_COUNT + 1];
static nav_msgs_msg_dds__Odometry_ odom;
static geometry_msgs_msg_dds__PoseStamped_ poses[QN_POSE_COUNT];

int fast_open(int domain, const char *address, const char *topic, const char *control,
              const char *peer, int reliable, int port) { return 0; }
int fast_pose_open(int index, const char *topic, int reliable) { return 0; }
void fast_close(void) {}
int fast_write(const nav_msgs_msg_dds__Odometry_ *msg)
{
    ++attempts[ODOM];
    odom = *msg;
    return failed & (1 << ODOM) ? -1 : 0;
}
int fast_write_pose(int index, const geometry_msgs_msg_dds__PoseStamped_ *msg)
{
    ++attempts[index];
    poses[index] = *msg;
    return failed & (1 << index) ? -1 : 0;
}

static int start(int odometry, const char *pose)
{
    const double floor[6] = {0};
    return qn_open_dds_outputs(0, "127.0.0.1", "/odom", "", 1, 1, 0, 0, floor, floor,
                               odometry, pose);
}

int main(void)
{
    CHECK(start(0, NULL) < 0);
    CHECK(start(0, "/odom") < 0);
    CHECK(start(1, "/eye") == 0);
    CHECK(qn_controllers_open("/left", "/right", 1) == 0);
    CHECK(qn_segment("segment", "child") == 0);
    pose_sample eye = {1., 1., 2., 3., {0, 0, 0, 1.02}};
    int mask;
    for (int i = 0; i < 4; ++i) {
        // Fail odometry on the first frame, then the pose, then each grip.
        failed = 1 << (ODOM - i);
        eye.seconds += .01;
        eye.x += .01;
        int result = qn_write_frame(&eye, &eye, &eye, &mask);
        CHECK(result == (i < 2 ? QN_PARTIAL_HEADSET : 0));
        CHECK(mask == (3 & ~failed));
        for (int j = 0; j <= ODOM; ++j)
            CHECK(attempts[j] == i + 1);
        CHECK(poses[QN_HEADSET].header.stamp.sec == odom.header.stamp.sec);
        CHECK(poses[QN_HEADSET].header.stamp.nanosec == odom.header.stamp.nanosec);
        CHECK(!strcmp(poses[QN_HEADSET].header.frame_id, "segment"));
        CHECK(poses[QN_HEADSET].pose.orientation.w == 1.);
        CHECK(odom.twist.covariance[0] == (i ? 0 : 1e6));
        CHECK(fabs(odom.twist.twist.linear.x - (i ? 1. : 0.)) < 1e-10);
    }
    CHECK(qn_write_frame(&eye, &eye, &eye, &mask) < 0 && !mask);
    for (int j = 0; j <= ODOM; ++j)
        CHECK(attempts[j] == 4);
    qn_close();
    CHECK(start(0, "/eye") == 0);
    CHECK(qn_segment("new", "child") == 0);
    CHECK(qn_write(&eye) == 0);
    CHECK(attempts[ODOM] == 4 && attempts[QN_HEADSET] == 5);
    CHECK(attempts[QN_LEFT] == 4 && attempts[QN_RIGHT] == 4);
    qn_close();

    CHECK(start(1, "/eye") == 0);
    CHECK(qn_controllers_open("/left", "/right", 1) == 0);
    CHECK(qn_segment("recovered", "child") == 0);
    // Both headset writers fail, but a grip can already expose the new segment.
    failed = (1 << ODOM) | (1 << QN_HEADSET) | (1 << QN_LEFT);
    CHECK(qn_write_frame(&eye, &eye, &eye, &mask) < 0 && mask == 2);
    CHECK(!strcmp(poses[QN_RIGHT].header.frame_id, "recovered"));
    CHECK(poses[QN_RIGHT].header.stamp.nanosec == odom.header.stamp.nanosec);
    CHECK(odom.twist.covariance[0] == 1e6);
    failed = 0;
    pose_sample stale = eye;
    eye.seconds += .01;
    eye.x += .01;
    CHECK(qn_write_frame(&eye, &eye, &stale, &mask) == 0 && mask == 1);
    CHECK(fabs(odom.twist.twist.linear.x - 1.) < 1e-10);
    eye.seconds += .01;
    pose_sample invalid = eye;
    invalid.q.w = NAN;
    CHECK(qn_write_frame(&eye, &invalid, &eye, &mask) == 0 && mask == 2);
    CHECK(attempts[QN_LEFT] == 6 && attempts[QN_RIGHT] == 6);
    CHECK(qn_write_frame(&invalid, &eye, &eye, &mask) < 0 && !mask);
    CHECK(attempts[QN_LEFT] == 6 && attempts[QN_RIGHT] == 6);
    eye.seconds += .01;
    CHECK(qn_write_frame(&eye, &eye, &eye, &mask) == 0 && mask == 3);
    CHECK(odom.twist.covariance[0] == 1e6);
    qn_close();
    return 0;
}
