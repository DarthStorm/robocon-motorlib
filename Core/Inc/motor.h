#ifndef MOTOR_H_
#define MOTOR_H_

#include "main.h"  // Gives both motor.h and motor.c access to uint16_t, HAL_StatusTypeDef, FDCAN types

#define MOTOR_STALE_MS 100U
#define MOTOR_COMMAND_MAX_RAW 16384

/**
 * @brief Stores the configuration, feedback and command state of a motor.
 */
typedef struct motor_typedef_struct {
    volatile uint16_t can_id;
    volatile uint16_t feedback_can_id;
    volatile uint16_t encoder_angle;
    volatile int16_t speed_rpm;
    volatile int16_t current_raw;
    volatile uint8_t temperature_c;
    volatile int16_t command_raw;
    volatile uint8_t interlock_active;
    volatile uint8_t has_valid_feedback;
    volatile uint32_t last_update_ms;
} Motor;

Motor create_motor(uint16_t can_id, uint16_t feedback_can_id);
HAL_StatusTypeDef send_motor_command(FDCAN_HandleTypeDef *hfdcan, Motor *motor);
void read_motor_feedback(Motor *motor, uint8_t *data);
uint8_t validate_motor_feedback(Motor *motor, FDCAN_RxHeaderTypeDef *header);
uint8_t check_motor_feedback_timeout(Motor *motor);
void set_motor_interlock(Motor *motor, uint8_t active);
void stop_motor(Motor *motor);
void set_motor_command(Motor *motor, int16_t command_raw);

#endif /* MOTOR_H_ */
