#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
int qn_clock_endpoints(const char *topic);
void qn_clock_received(const char *text);
void qn_clock_send(const char *text);
void qn_clock_close(void);
// 0 means that aligned poses are withheld, -1 selects the legacy headset wall-clock anchor.
int64_t qn_clock_stamp(int64_t raw_ns);
#ifdef __cplusplus
}
#endif
