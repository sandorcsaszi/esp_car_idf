#pragma once

/**
 * @file config.h
 * @brief Hardware and control configuration constants.
 */

#include "driver/ledc.h"

/// I2C pins and settings.
#define I2C_MASTER_SCL_IO 1
#define I2C_MASTER_SDA_IO 0
#define I2C_MASTER_NUM I2C_NUM_0
#define I2C_MASTER_FREQ_HZ 100000

/// Motor driver pins.
#define ENA_PIN 4
#define IN1_PIN 5
#define IN2_PIN 6
#define ENB_PIN 11
#define IN3_PIN 12
#define IN4_PIN 13

/// LEDC PWM settings.
#define LEDC_TIMER LEDC_TIMER_0
#define LEDC_MODE LEDC_LOW_SPEED_MODE
#define LEDC_CHANNEL_0 LEDC_CHANNEL_0
#define LEDC_CHANNEL_1 LEDC_CHANNEL_1
#define LEDC_DUTY_RES LEDC_TIMER_13_BIT
#define LEDC_FREQUENCY 1000
#define LEDC_MAX_DUTY 8191
#define LEDC_MIN_START_DUTY 4000

/// BMI160 I2C address.
#define BMI160_I2C_ADDR 0x68

/// Default straight-line trim (+ to right motor).
#define STRAIGHT_TRIM_DEFAULT 0

/// Soft-start ramp and direction change braking.
#define SOFT_START_STEPS 8
#define SOFT_START_STEP_DELAY_MS 15
#define DIR_CHANGE_BRAKE_MS 120
