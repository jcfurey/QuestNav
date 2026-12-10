// Native ABI used by Unity and the standalone interoperability test.
#pragma once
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
int qn_segment(const char *parent, const char *child);
int qn_set_model(int adaptive, const double *pose, const double *twist);
int qn_take_control(char *out, int capacity);
int qn_write(const pose_sample *sample);
int qn_readers(void);
void qn_close(void);
int qn_poll_control(void);
void qn_restore_model(void);
#ifdef __cplusplus
}
#endif
