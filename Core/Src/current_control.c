#include "current_control.h"

static int16_t clamp_current_raw(int32_t current_raw)
{
    if (current_raw > C610_CURRENT_MAX_RAW)
        return C610_CURRENT_MAX_RAW;
    if (current_raw < -C610_CURRENT_MAX_RAW)
        return -C610_CURRENT_MAX_RAW;
    return (int16_t)current_raw;
}

void current_controller_set_target(CurrentController *controller, int32_t target_raw)
{
    if (controller == 0)
        return;

    controller->target_raw = clamp_current_raw(target_raw);
}

int16_t current_controller_update(CurrentController *controller, uint32_t elapsed_ms)
{
    uint64_t accumulated_raw_ms;
    uint64_t movement_raw;
    int32_t difference;

    if (controller == 0)
        return 0;

    /* Keep every ramped setpoint inside the C610 command protocol range. */
    controller->setpoint_raw = clamp_current_raw(controller->setpoint_raw);
    difference = (int32_t)controller->target_raw - controller->setpoint_raw;
    if (difference == 0)
    {
        controller->fractional_raw_ms = 0U;
        return controller->setpoint_raw;
    }

    /* Carry fractional raw-count milliseconds to avoid timing-dependent rounding. */
    accumulated_raw_ms = (uint64_t)CURRENT_RAMP_RAW_PER_S * elapsed_ms +
                         controller->fractional_raw_ms;
    movement_raw = accumulated_raw_ms / 1000U;
    controller->fractional_raw_ms =
        (uint32_t)(accumulated_raw_ms % 1000U);

    if (movement_raw >= (uint64_t)(difference > 0 ? difference : -difference))
    {
        controller->setpoint_raw = controller->target_raw;
        controller->fractional_raw_ms = 0U;
    }
    else if (movement_raw != 0U)
    {
        int32_t next = (int32_t)controller->setpoint_raw +
                       (difference > 0 ? (int32_t)movement_raw : -(int32_t)movement_raw);
        controller->setpoint_raw = clamp_current_raw(next);
    }

    return controller->setpoint_raw;
}
