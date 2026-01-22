#include <stdint.h>

#include "ble.h"
#include "config.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "control.h"
#include "imu.h"
#include "motor.h"
#include "nvs_flash.h"
#include "state.h"

/**
 * @file main.c
 * @brief Application entrypoint and main loop.
 */

void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << IN1_PIN) | (1ULL << IN2_PIN) | (1ULL << IN3_PIN) | (1ULL << IN4_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    ESP_ERROR_CHECK(i2c_master_init());
    ESP_ERROR_CHECK(bmi160_init());
    ledc_init();
    ble_stack_init();

    calibrate_gyro();
    lastTimeMs = esp_timer_get_time() / 1000;

    while (1) {
        uint64_t nowMs = esp_timer_get_time() / 1000;
        float dt = (nowMs - lastTimeMs) / 1000.0f;
        lastTimeMs = nowMs;
        if (!deviceConnected && !stopRequested) {
            stop_all();
            stopRequested = true;
            reset_angle();
        }

        imu_update_global(dt);
        rc_update(dt);

        gyro_log_div++;
        if ((conn_watchdog_div++ % 25) == 0) { // ~0.5s watchdog
            check_connection_alive();
            ensure_advertising();
        }
        vTaskDelay(pdMS_TO_TICKS(deviceConnected ? 20 : 200));
    }
}
