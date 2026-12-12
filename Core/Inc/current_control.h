#ifndef CURRENT_CONTROL_H_
#define CURRENT_CONTROL_H_

#include <stdint.h>

/* C610 protocol range: +/-10000 raw counts represents +/-10 A. */
#define C610_CURRENT_MAX_RAW    10000
#define CURRENT_RAMP_RAW_PER_S  20000U

typedef struct {
    int16_t target_raw;
    int16_t setpoint_raw;
    uint32_t fractional_raw_ms;
} CurrentController;

/* Set a requested current; the target is clamped to the C610 protocol range. */
void current_controller_set_target(CurrentController *controller, int32_t target_raw);

/* Move the setpoint toward the target using elapsed milliseconds. */
int16_t current_controller_update(CurrentController *controller, uint32_t elapsed_ms);

#endif /* CURRENT_CONTROL_H_ */
