// Fast DDS endpoint. A single Unity thread owns both endpoints.
#pragma once
#include "Odometry.h"
#ifdef __cplusplus
extern "C" {
#endif
#define QN_ODOM_RIHS "RIHS01_3cc97dc7fb7502f8714462c526d369e35b603cfc34d946e3f2eda2766dfec6e0"
#define QN_POSE_RIHS "RIHS01_10f3786d7d40fd2b54367835614bff85d4ad3b5dab62bf8bca0cc232d73b4cd8"
#define QN_STRING_RIHS "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18"
#define QN_ODOM_HASH "typehash=" QN_ODOM_RIHS ";"
#define QN_POSE_HASH "typehash=" QN_POSE_RIHS ";"
#define QN_STRING_HASH "typehash=" QN_STRING_RIHS ";"
enum { QN_LEFT, QN_RIGHT, QN_HEADSET, QN_POSE_COUNT };
int fast_open(int domain, const char *address, const char *topic, const char *control,
              const char *peer, int reliable, int tcp_port);
int fast_tracking_open(const char *topic);
int fast_tracking_send(const char *text);
int fast_clock_open(const char *query, const char *reply);
int fast_clock_send(const char *text);
void fast_close(void);
int fast_readers(void);
int fast_write(const nav_msgs_msg_dds__Odometry_ *message);
int fast_pose_open(int index, const char *topic, int reliable);
int fast_write_pose(int index, const geometry_msgs_msg_dds__PoseStamped_ *message);
int fast_take_control(char *output, int capacity);
#ifdef __cplusplus
}
#endif
