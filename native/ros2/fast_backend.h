// Fast DDS endpoint. A single Unity thread owns both endpoints.
#pragma once
#include "Odometry.h"
#ifdef __cplusplus
extern "C" {
#endif
#define QN_ODOM_HASH                                                                               \
    "typehash=RIHS01_3cc97dc7fb7502f8714462c526d369e35b603cfc34d946e3f2eda2766dfec6e0;"
#define QN_STRING_HASH                                                                             \
    "typehash=RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18;"
int fast_open(int domain, const char *address, const char *topic, const char *control,
              const char *peer, int reliable);
int fast_clock_open(const char *query, const char *reply);
int fast_clock_send(const char *text);
void fast_close(void);
int fast_readers(void);
int fast_write(const nav_msgs_msg_dds__Odometry_ *message);
int fast_take_control(char *output, int capacity);
#ifdef __cplusplus
}
#endif
