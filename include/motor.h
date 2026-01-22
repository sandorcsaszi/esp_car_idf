#pragma once

/**
 * @file motor.h
 * @brief Motor driver interface.
 */

/**
 * @brief Initialize LEDC PWM channels for motors.
 */
void ledc_init(void);

/**
 * @brief Drive motors with signed speeds.
 *
 * @param speedA Left motor speed (-255..255).
 * @param speedB Right motor speed (-255..255).
 */
void motor_control(int speedA, int speedB);

/**
 * @brief Drive motors with a short soft-start ramp and direction-change brake.
 *
 * @param speedA Left motor speed (-255..255).
 * @param speedB Right motor speed (-255..255).
 */
void motor_control_soft(int speedA, int speedB);

/**
 * @brief Stop both motors immediately.
 */
void stop_all(void);
