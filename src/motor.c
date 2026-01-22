#include "motor.h"

#include <stdlib.h>

#include "config.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "state.h"

void ledc_init(void) {
    ledc_timer_config_t ledc_timer = {
        .speed_mode = LEDC_MODE,
        .timer_num = LEDC_TIMER,
        .duty_resolution = LEDC_DUTY_RES,
        .freq_hz = LEDC_FREQUENCY,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&ledc_timer);

    ledc_channel_config_t ch0 = {
        .speed_mode = LEDC_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER,
        .intr_type = LEDC_INTR_DISABLE,
        .gpio_num = ENA_PIN,
        .duty = 0,
        .hpoint = 0,
    };
    ledc_channel_config(&ch0);

    ledc_channel_config_t ch1 = ch0;
    ch1.channel = LEDC_CHANNEL_1;
    ch1.gpio_num = ENB_PIN;
    ledc_channel_config(&ch1);
}

void motor_control(int speedA, int speedB) {
    if (stopRequested || !deviceConnected) {
        speedA = 0;
        speedB = 0;
    }
    float leftFactor = 1.1f;
    int adjustedSpeedB = (int)(speedB * leftFactor);
    int dutyA = abs(speedA);
    if (dutyA > 255) dutyA = 255;
    dutyA = (dutyA * LEDC_MAX_DUTY) / 255;
    if (speedA != 0 && dutyA < LEDC_MIN_START_DUTY) dutyA = LEDC_MIN_START_DUTY;
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_0, dutyA);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_0);
    gpio_set_level(IN1_PIN, dutyA == 0 ? 0 : (speedA > 0));
    gpio_set_level(IN2_PIN, dutyA == 0 ? 0 : (speedA < 0));

    int dutyB = abs(adjustedSpeedB);
    if (dutyB > 255) dutyB = 255;
    dutyB = (dutyB * LEDC_MAX_DUTY) / 255;
    if (adjustedSpeedB != 0 && dutyB < LEDC_MIN_START_DUTY) dutyB = LEDC_MIN_START_DUTY;
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_1, dutyB);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_1);
    gpio_set_level(IN3_PIN, dutyB == 0 ? 0 : (adjustedSpeedB > 0));
    gpio_set_level(IN4_PIN, dutyB == 0 ? 0 : (adjustedSpeedB < 0));
}

void stop_all(void) {
    motor_control(0, 0);
}

void motor_control_soft(int speedA, int speedB) {
    static int lastA = 0;
    static int lastB = 0;

    if (stopRequested || !deviceConnected) {
        lastA = 0;
        lastB = 0;
        motor_control(0, 0);
        return;
    }

    bool dirChangeA = (lastA != 0) && (speedA != 0) && ((lastA > 0) != (speedA > 0));
    bool dirChangeB = (lastB != 0) && (speedB != 0) && ((lastB > 0) != (speedB > 0));
    if (dirChangeA || dirChangeB) {
        motor_control(0, 0);
        vTaskDelay(pdMS_TO_TICKS(DIR_CHANGE_BRAKE_MS));
        lastA = 0;
        lastB = 0;
    }

    int steps = SOFT_START_STEPS;
    if (steps < 1) {
        motor_control(speedA, speedB);
        lastA = speedA;
        lastB = speedB;
        return;
    }

    for (int i = 1; i <= steps; i++) {
        int curA = lastA + ((speedA - lastA) * i) / steps;
        int curB = lastB + ((speedB - lastB) * i) / steps;
        motor_control(curA, curB);
        vTaskDelay(pdMS_TO_TICKS(SOFT_START_STEP_DELAY_MS));
        if (stopRequested || !deviceConnected) {
            lastA = 0;
            lastB = 0;
            return;
        }
    }

    lastA = speedA;
    lastB = speedB;
}
