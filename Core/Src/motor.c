#include "motor.h"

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
    motor -> encoder_angle =
        ((uint16_t) data[0] << 8) | data[1];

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

    if (active) {
        motor -> command_raw = 0;
    }
}


/**
 * @brief Sets the requested motor command to zero.
 *
 * This changes the software command only.
 *
 * @param motor Pointer to the motor structure.
 */
void stop_motor(Motor * motor) {
    if (motor != NULL)
        motor -> command_raw = 0;
}

/**
 * @brief Sets a clamped motor command.
 *
 * @param motor       Pointer to the motor structure.
 * @param command_raw Requested raw CAN motor command.
 */
void set_motor_command(Motor * motor, int16_t command_raw) {
    if (motor == NULL)
        return;

    if (motor -> interlock_active) {
        motor -> command_raw = 0;
        return;
    }

    if (command_raw > MOTOR_COMMAND_MAX_RAW)
        command_raw = MOTOR_COMMAND_MAX_RAW;
    else if (command_raw < -MOTOR_COMMAND_MAX_RAW)
        command_raw = -MOTOR_COMMAND_MAX_RAW;

    motor -> command_raw = command_raw;
}
