#ifndef CURRENT_CONTROL_H_
#define CURRENT_CONTROL_H_

#include <stdint.h>

/* C610 current command scale: +/-10000 raw counts represents +/-10 A. */
#define CURRENT_LIMIT_RAW       1200
#define CURRENT_RAMP_RAW_PER_S  20000U

typedef struct {
    int16_t target_raw;
    int16_t setpoint_raw;
    uint32_t fractional_raw_ms;
} CurrentController;

/* Set a requested current; the target is symmetrically clamped to the limit. */
void current_controller_set_target(CurrentController *controller, int32_t target_raw);

/* Move the setpoint toward the target using elapsed milliseconds. */
int16_t current_controller_update(CurrentController *controller, uint32_t elapsed_ms);

#endif /* CURRENT_CONTROL_H_ */
