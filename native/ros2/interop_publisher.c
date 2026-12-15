// Deterministic pose source. Runs against the same library on Linux or Android.
#include "publisher.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static void sleep_ms(int ms)
{
    struct timespec delay = {.tv_nsec = ms * 1000000L};
    nanosleep(&delay, NULL);
}

static int rejects_invalid(pose_sample s)
{
    pose_sample bad[] = {s, s, s, s, s, s, s, s, s, s};
    bad[0].seconds = NAN;
    bad[1].seconds = INFINITY;
    bad[2].seconds = 1e12;
    bad[3].seconds = -1;
    bad[4].x = NAN;
    bad[5].y = INFINITY;
    bad[6].z = -INFINITY;
    bad[7].q = (quat){0};
    bad[8].q.x = NAN;
    bad[9].q.w = 2;
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i)
        if (qn_write(&bad[i]) >= 0)
            return 0;
    return qn_write(NULL) < 0;
}

int main(int argc, char **argv)
{
    if (argc != 6 && argc != 10 && argc != 12) {
        fprintf(stderr, "usage: %s domain address topic cyclone|fastdds|zenoh peer-or-empty "
                        "[reliable port udp humble [odom|both|pose controllers]]\n", argv[0]);
        return 2;
    }
    double pose[] = {.01, .02, .03, .04, .05, .06};
    double twist[] = {.1, .2, .3, .4, .5, .6};
    int reliable = argc == 6 || atoi(argv[6]);
    const char *mode = argc == 12 ? argv[10] : "odom";
    int odometry = strcmp(mode, "pose") != 0;
    const char *headset = strcmp(mode, "odom") ? "/questnav_test/headset/pose" : NULL;
    int controllers = argc != 12 || atoi(argv[11]);
    int opened;
    if (!strcmp(argv[4], "zenoh")) {
        opened = qn_open_zenoh_outputs(atoi(argv[1]), argv[2], argv[3], "", argv[5],
                                       argc == 6 ? 7447 : atoi(argv[7]), argc >= 10 && atoi(argv[8]),
                                       reliable, argc >= 10 && atoi(argv[9]), 1, pose, twist,
                                       odometry, headset);
    } else {
        int tcp_port = argc >= 10 && !atoi(argv[8]) ? atoi(argv[7]) : 0;
        opened = qn_open_dds_outputs(atoi(argv[1]), argv[2], argv[3], argv[5], reliable,
                                     !strcmp(argv[4], "fastdds"), tcp_port, 1, pose, twist,
                                     odometry, headset);
    }
    if (opened != 0)
        return 3;
    int status = 4;
    int ready = !odometry;
    const char *left_topic = "/questnav_test/left_controller/pose";
    const char *right_topic = "/questnav_test/right_controller/pose";
    if (qn_controllers_open(left_topic, left_topic, reliable) >= 0 ||
        qn_controllers_open(argv[3], right_topic, reliable) >= 0 ||
        (headset && qn_controllers_open(left_topic, headset, reliable) >= 0) ||
        (controllers && qn_controllers_open(left_topic, right_topic, reliable) != 0))
        goto done;
    for (int i = 0; i < 1000 && !(ready && qn_readers()); i++) {
        if (qn_poll_control() > 0)
            ready = 1;
        sleep_ms(10);
    }
    if (!ready || qn_readers() <= 0) {
        fprintf(stderr, "waiting for readers (%d) and retained config (%d)\n", qn_readers(), ready);
        goto done;
    }
    if (qn_segment("quest_local_test", "quest_link") < 0)
        goto done;
    // Give the other independently discovered readers time to match as well.
    sleep_ms(300);
    int fixed = !odometry;
    for (int i = 0; i <= 350; i++) {
        double t = i * .01;
        double angle = 1.5707963267948966 + t;
        double flip = (i % 2) ? -1 : 1;
        pose_sample s = {t, t * t, 0, 0, {0, 0, flip * sin(angle / 2), flip * cos(angle / 2)}};
        // While adaptive covariance is active, reject malformed poses without
        // consuming this timestamp. The next good pose must restart velocity.
        if (i == 70 && !rejects_invalid(s))
            goto done;
        if (i == 80) {
            s.q.z *= 1.02;
            s.q.w *= 1.02;
        }
        if (qn_poll_control() > 0)
            fixed = 1;
        if (i == 300 && qn_segment("quest_local_reset", "quest_link") < 0)
            goto done;
        pose_sample left = {t, t, .25, .5, {0, 0, 0, 1.02}};
        pose_sample right = {t, t, -.25, .5, {.5, -.5, .5, -.5}};
        // Missing, invalid and stale grips all suppress only the affected hand.
        if (i == 100)
            left.q = (quat){0};
        if (i == 101)
            right.x = NAN;
        if (i == 102)
            left.seconds -= .01;
        int mask = 0, has_left = i < 40 || i >= 60, has_right = i < 160 || i >= 180;
        int expected = (has_left && i != 100 && i != 102 ? 1 : 0) |
                       (has_right && i != 101 ? 2 : 0);
        if (qn_write_frame(&s, has_left ? &left : NULL, has_right ? &right : NULL, &mask) != 0 ||
            mask != (controllers ? expected : 0))
            goto done;
        sleep_ms(10);
    }
    status = fixed ? 0 : 5;
done:
    qn_close();
    if (status)
        fprintf(stderr, "interop publisher failure %d\n", status);
    return status;
}
