#include "motor.h"
#include "current_control.h"

/**
 * @brief Creates and initialises a Motor structure.
 *
 * @param can_id          CAN ID used for sending commands.
 * @param feedback_can_id CAN ID used for receiving feedback.
 * @return Initialised Motor structure.
 */
Motor create_motor(uint16_t can_id, uint16_t feedback_can_id) {
    Motor motor = {
        0
    }; // set all to 0;

    // initialize all variables
    motor.can_id = can_id;
    motor.feedback_can_id = feedback_can_id;
    motor.command_raw = 0;
    motor.current_controller.target_raw = 0;
    motor.current_controller.setpoint_raw = 0;
    motor.current_controller.fractional_raw_ms = 0U;
    position_controller_init(&motor.position_pid);
    motor.interlock_active = 0;
    motor.has_valid_feedback = 0;
    motor.last_update_ms = 0;

    return motor;
}

/**
 * @brief Sends the motor's stored command through CAN.
 *
 * @param hfdcan Pointer to the STM32 FDCAN peripheral handle.
 * @param motor  Pointer to the motor structure.
 * @return HAL status indicating whether the message was queued.
 */
HAL_StatusTypeDef send_motor_command(
    FDCAN_HandleTypeDef * hfdcan,
    Motor * motor) {
    if (hfdcan == NULL || motor == NULL)
        return HAL_ERROR;

    if (motor -> interlock_active)
        return HAL_ERROR;

    FDCAN_TxHeaderTypeDef tx = {
        0
    };
    uint8_t data[8] = {
        0
    };

    // hardcoded for now
    // TODO: change upon getting multiple motors
    data[0] = (uint8_t)(motor -> command_raw >> 8);
    data[1] = (uint8_t) motor -> command_raw;

    tx.Identifier = motor -> can_id;

    tx.IdType = FDCAN_STANDARD_ID;
    tx.TxFrameType = FDCAN_DATA_FRAME;
    tx.DataLength = FDCAN_DLC_BYTES_8;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch = FDCAN_BRS_OFF;
    tx.FDFormat = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;

    return HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, & tx, data);
}

/**
 * @brief Decodes received CAN feedback and stores it into the Motor structure.
 *
 * @param motor Pointer to the motor structure.
 * @param data  Pointer to the received CAN data bytes.
 */
void read_motor_feedback(Motor * motor, uint8_t * data) {
    if (motor == NULL || data == NULL)
        return;

    // combine two numbers into 1: 0x12 and 0x34 -> 0x1234
    uint16_t new_encoder_angle =
        (uint16_t)((((uint16_t)data[0] << 8) | data[1]) & 0x1FFFU);

    /*
     * Unwrap the 13-bit rotor encoder using the shortest signed step per frame.
     * A valid sample interval must be short enough that the rotor cannot move
     * half a revolution or more; otherwise direction across wrap is ambiguous.
     */
    if (!motor->encoder_initialized)
    {
        motor->encoder_unwrapped_ticks = new_encoder_angle;
        motor->encoder_initialized = 1U;
    }
    else
    {
        int32_t delta = (int32_t)new_encoder_angle - motor->encoder_angle;
        if (delta > 4095)
            delta -= 8192;
        else if (delta < -4096)
            delta += 8192;
        motor->encoder_unwrapped_ticks += delta;
    }
    motor->encoder_angle = new_encoder_angle;

    motor -> speed_rpm =
        (int16_t)(((uint16_t) data[2] << 8) | data[3]);

    motor -> current_raw =
        (int16_t)(((uint16_t) data[4] << 8) | data[5]);

    motor -> temperature_c = data[6];

    motor -> has_valid_feedback = 1;
    motor -> last_update_ms = HAL_GetTick();
}

/**
 * @brief Validates an incoming CAN feedback frame.
 *
 * Checks whether the frame belongs to this motor,
 * contains 8 data bytes and uses a standard CAN ID.
 *
 * @param motor  Pointer to the motor structure.
 * @param header Pointer to the received CAN header.
 * @return 1 if valid, 0 otherwise.
 */
uint8_t validate_motor_feedback(
    Motor * motor,
    FDCAN_RxHeaderTypeDef * header) {
    if (motor == NULL || header == NULL)
        return 0;

    // is it meant for motor? (if diff. can id)
    if (header -> Identifier != motor -> feedback_can_id)
        return 0;

    // is it 8 bytes?
    if (header -> DataLength != FDCAN_DLC_BYTES_8)
        return 0;

    // is it a standard CAN frame?
    if (header -> IdType != FDCAN_STANDARD_ID)
        return 0;

    if (header -> RxFrameType != FDCAN_DATA_FRAME)
        return 0;

    return 1; // true
}


/**
 * @brief Checks whether motor feedback has timed out.
 *
 * @param motor Pointer to the motor structure.
 * @return 1 if feedback is missing or stale, 0 otherwise.
 */
uint8_t check_motor_feedback_timeout(Motor * motor) {
    if (motor == NULL)
        return 1;

    if (!motor -> has_valid_feedback)
        return 1; // No feedback received yet

    if ((HAL_GetTick() - motor -> last_update_ms) > MOTOR_STALE_MS)
        return 1; // Feedback is stale

    return 0; // Feedback is recent
}

/**
 * @brief Updates the motor's interlock state.
 *
 * Clears the requested command when the interlock is active.
 *
 * @param motor  Pointer to the motor structure.
 * @param active Interlock state (1 = active, 0 = inactive).
 */
void set_motor_interlock(Motor * motor, uint8_t active) {
    if (motor == NULL)
        return;

    motor -> interlock_active = (active != 0U);

    if (motor->interlock_active) {
        motor->command_raw = 0;
        current_controller_set_target(&motor->current_controller, 0);
    }
}


/**
 * @brief Immediately clears the raw motor command and ramp target.
 *
 * This changes the software command only.
 *
 * @param motor Pointer to the motor structure.
 */
void stop_motor(Motor * motor) {
    if (motor != NULL) {
        motor->command_raw = 0;
        current_controller_set_target(&motor->current_controller, 0);
    }
}

/**
 * @brief Sets an immediate raw command, clamped to the C610 protocol range.
 *
 * @param motor       Pointer to the motor structure.
 * @param command_raw Requested C610 current in raw counts (10000 = 10 A).
 */
void set_motor_command(Motor * motor, int16_t command_raw) {
    if (motor == NULL)
        return;

    if (motor->interlock_active) {
        motor->command_raw = 0;
        current_controller_set_target(&motor->current_controller, 0);
        return;
    }

    if (command_raw > C610_CURRENT_MAX_RAW)
        command_raw = C610_CURRENT_MAX_RAW;
    else if (command_raw < -C610_CURRENT_MAX_RAW)
        command_raw = -C610_CURRENT_MAX_RAW;

    motor->command_raw = command_raw;
}

/** Advances the capped current output using the elapsed control time. */
void update_motor_current_ramp(Motor *motor, uint32_t elapsed_ms) {
    if (motor == NULL)
        return;

    motor->command_raw = current_controller_update(
        &motor->current_controller, elapsed_ms);
}

/*
 * Convert unwrapped rotor ticks to continuous output-shaft degrees:
 *   rotor revolutions = ticks / 8192
 *   output revolutions = rotor revolutions / 36 (gear reduction)
 *   output degrees = output revolutions * 360
 */
float get_motor_output_angle_deg(const Motor *motor) {
    int64_t encoder_ticks;
    uint32_t primask;

    if (motor == NULL || !motor->encoder_initialized)
        return 0.0f;

    /* Keep the 64-bit encoder read coherent against the CAN receive ISR. */
    primask = __get_PRIMASK();
    __disable_irq();
    encoder_ticks = motor->encoder_unwrapped_ticks;
    __set_PRIMASK(primask);

    return (float)encoder_ticks * 360.0f /
           (8192.0f * 36.0f);
}

void set_motor_position_target_deg(Motor *motor, float target_deg) {
    if (motor == NULL)
        return;

    position_controller_set_target(&motor->position_pid, target_deg);
}

void update_motor_position_control(Motor *motor, uint32_t elapsed_ms) {
    float measured_deg;
    float error_deg;
    uint8_t stalled;
    int16_t current_target_raw;

    if (motor == NULL)
        return;

    /* Avoid interpreting a zero-tick interval as a zero-current request. */
    if (elapsed_ms == 0U)
        return;

    if (motor->interlock_active || check_motor_feedback_timeout(motor))
    {
        current_controller_set_target(&motor->current_controller, 0);
        position_controller_reset(&motor->position_pid);
        return;
    }

    measured_deg = get_motor_output_angle_deg(motor);
    error_deg = motor->position_pid.target_deg - measured_deg;

    /* Near-zero rotor speed with persistent angle error indicates contact/stall. */
    stalled = ((motor->speed_rpm >= -3 && motor->speed_rpm <= 3) &&
               (error_deg > 1.0f || error_deg < -1.0f));

    /* PID output becomes the target for the retained ramp module. */
    current_target_raw = position_controller_update(
        &motor->position_pid,
        measured_deg,
        (float)elapsed_ms / 1000.0f,
        stalled);
    current_controller_set_target(&motor->current_controller, current_target_raw);
}
