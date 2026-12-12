#ifndef POSITION_CONTROL_H_
#define POSITION_CONTROL_H_

#include <stdint.h>

/*
 * Discrete position PID state.
 *
 * Input and error units are gripper/output-shaft degrees. Output units are
 * signed C610 current command counts (1000 counts = 1 A). The PID is
 * independent of HAL; callers provide the measured dt in seconds.
 */
typedef struct {
    float kp;                    /* raw counts / degree */
    float ki;                    /* raw counts / (degree * second) */
    float kd;                    /* raw counts * second / degree */
    float output_limit_raw;      /* symmetric PID output clamp */
    float integral_limit_deg_s;  /* symmetric limit on accumulated error */
    float integral_deg_s;        /* sum(error_deg * dt_seconds) */
    float previous_error_deg;    /* used for the discrete derivative */
    float target_deg;            /* requested output-shaft angle */
    uint8_t initialized;
} PositionController;

void position_controller_init(PositionController *pid);
/* Set an output-shaft target in degrees, in the same coordinate as feedback. */
void position_controller_set_target(PositionController *pid, float target_deg);
void position_controller_reset(PositionController *pid);
int16_t position_controller_update(PositionController *pid,
                                   float measured_deg,
                                   float dt_seconds,
                                   uint8_t motor_stalled);

#endif /* POSITION_CONTROL_H_ */
