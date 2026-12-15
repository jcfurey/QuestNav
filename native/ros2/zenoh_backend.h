#pragma once
#include "Odometry.h"
#ifdef __cplusplus
extern "C" {
#endif
int zenoh_open(int domain, const char *address, const char *topic, const char *ns,
               const char *router, int port, int udp, int reliable, int humble);
int zenoh_tracking_open(const char *topic);
int zenoh_tracking_send(const char *text);
int zenoh_clock_open(const char *query, const char *reply);
void zenoh_clock_send(const char *text);
int zenoh_write(const nav_msgs_msg_dds__Odometry_ *message);
int zenoh_pose_open(int index, const char *topic, int reliable);
int zenoh_write_pose(int index, const geometry_msgs_msg_dds__PoseStamped_ *message);
int zenoh_take_control(char *out, int capacity);
int zenoh_readers(void);
void zenoh_close(void);
#ifdef __cplusplus
}
#endif
