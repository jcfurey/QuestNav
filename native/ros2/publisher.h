// Native ABI used by Unity and the standalone interoperability test.
#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    double x, y, z, w;
} quat;
typedef struct {
    double seconds, x, y, z;
    quat q;
} pose_sample;
int qn_open(int domain, const char *address, const char *topic, const char *peer, int reliable,
            int fast, int adaptive, const double *pose_variance, const double *twist_variance);
int qn_open_dds(int domain, const char *address, const char *topic, const char *peer, int reliable,
                int fast, int tcp_port, int adaptive, const double *pose_variance,
                const double *twist_variance);
int qn_open_zenoh(int domain, const char *address, const char *topic, const char *ns,
                  const char *router, int port, int udp, int reliable, int humble, int adaptive,
                  const double *pose_variance, const double *twist_variance);
int qn_segment(const char *parent, const char *child);
int qn_set_model(int adaptive, const double *pose, const double *twist);
int qn_take_control(char *out, int capacity);
int qn_write(const pose_sample *sample);
// Open both grip writers once per connection, before the first frame.
int qn_controllers_open(const char *left_topic, const char *right_topic, int reliable);
// Return the headset write result. A NULL or untracked grip is skipped.
// published receives the successfully written grip mask (left 1, right 2).
int qn_write_frame(const pose_sample *head, const pose_sample *left, const pose_sample *right,
                   int *published);
int qn_readers(void);
// Optional robot-time mode uses CLOCK_BOOTTIME at pose acquisition and for both probe stamps.
int qn_clock_open(const char *topic, const char *session);
double qn_sample_seconds(void);
void qn_clock_tick(void);
int qn_clock_ready(void);
void qn_close(void);
int qn_poll_control(void);
void qn_restore_model(void);
#ifdef __cplusplus
}
#endif
