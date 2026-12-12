#include "position_control.h"
#include "current_control.h"

#define PID_DEFAULT_KP                 20.0f
#define PID_DEFAULT_KI                  0.5f
#define PID_DEFAULT_KD                  0.2f
#define PID_DEFAULT_OUTPUT_LIMIT_RAW  ((float)C610_CURRENT_MAX_RAW)
#define PID_DEFAULT_INTEGRAL_LIMIT     600.0f

/*
 * Gains map angle error (degrees) to C610 current raw counts:
 *   P = kp * error
 *   I = ki * integral(error * dt)
 *   D = kd * (error - previous_error) / dt
 * The final sum is a signed current request; CurrentController applies its
 * own hard cap and slew rate after this function returns.
 */
static float clamp_float(float value, float limit)
{
    if (value > limit)
        return limit;
    if (value < -limit)
        return -limit;
    return value;
}

void position_controller_init(PositionController *pid)
{
    if (pid == 0)
        return;

    pid->kp = PID_DEFAULT_KP;
    pid->ki = PID_DEFAULT_KI;
    pid->kd = PID_DEFAULT_KD;
    pid->output_limit_raw = PID_DEFAULT_OUTPUT_LIMIT_RAW;
    pid->integral_limit_deg_s = PID_DEFAULT_INTEGRAL_LIMIT;
    pid->target_deg = 0.0f;
    position_controller_reset(pid);
}

void position_controller_set_target(PositionController *pid, float target_deg)
{
    if (pid != 0)
        pid->target_deg = target_deg;
}

void position_controller_reset(PositionController *pid)
{
    if (pid == 0)
        return;

    pid->integral_deg_s = 0.0f;
    pid->previous_error_deg = 0.0f;
    pid->initialized = 0U;
}

int16_t position_controller_update(PositionController *pid,
                                   float measured_deg,
                                   float dt_seconds,
                                   uint8_t motor_stalled)
{
    float error_deg;
    float derivative;
    float integral_candidate;
    float unconstrained_output;
    float output;

    if (pid == 0 || dt_seconds <= 0.0f)
        return 0;

    /* Positive error requests positive current according to the motor wiring. */
    error_deg = pid->target_deg - measured_deg;

    /*
     * Discrete derivative: change in angle error divided by actual elapsed
     * seconds. The first sample has no previous interval, so D starts at zero.
     */
    derivative = pid->initialized ?
        (error_deg - pid->previous_error_deg) / dt_seconds : 0.0f;

    /*
     * Integrate error using actual dt, then bound the accumulated degree-seconds.
     * Freeze it at a detected stall/contact, or when the trial output is already
     * saturated and this error would push it farther into saturation (anti-windup).
     */
    integral_candidate = pid->integral_deg_s;
    if (!motor_stalled && pid->ki != 0.0f)
    {
        float proposed_integral = clamp_float(
            pid->integral_deg_s + error_deg * dt_seconds,
            pid->integral_limit_deg_s);
        float proposed_output = pid->kp * error_deg +
                                pid->ki * proposed_integral +
                                pid->kd * derivative;

        if (!((proposed_output > pid->output_limit_raw && error_deg > 0.0f) ||
              (proposed_output < -pid->output_limit_raw && error_deg < 0.0f)))
            integral_candidate = proposed_integral;
    }

    pid->integral_deg_s = integral_candidate;
    /* Combine P, I and D in raw current counts, then enforce the PID output cap. */
    unconstrained_output = pid->kp * error_deg +
                           pid->ki * pid->integral_deg_s +
                           pid->kd * derivative;
    output = clamp_float(unconstrained_output, pid->output_limit_raw);
    pid->previous_error_deg = error_deg;
    pid->initialized = 1U;

    /* Round to the nearest integer raw count before passing it to current control. */
    return (int16_t)(output >= 0.0f ? output + 0.5f : output - 0.5f);
}
