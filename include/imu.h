#pragma once

/**
 * @file imu.h
 * @brief BMI160 IMU utilities.
 */

#include "esp_err.h"

/**
 * @brief Initialize I2C master.
 */
esp_err_t i2c_master_init(void);

/**
 * @brief Initialize BMI160 for gyro usage.
 */
esp_err_t bmi160_init(void);

/**
 * @brief Read averaged gyro Z value in dps.
 */
float get_averaged_gyro_z(void);

/**
 * @brief Calibrate gyro offset and reset angle integrator.
 */
void calibrate_gyro(void);

/**
 * @brief Reset filtered gyro and integrated angle.
 */
void reset_angle(void);

/**
 * @brief Update global gyro state (filtered rate and integrated angle).
 *
 * @param dt Seconds since last update.
 */
void imu_update_global(float dt);
