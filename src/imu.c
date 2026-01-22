#include "imu.h"

#include <math.h>

#include "config.h"
#include "driver/i2c.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "state.h"

static esp_err_t bmi160_write_reg(uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {reg, val};
    return i2c_master_write_to_device(I2C_MASTER_NUM, BMI160_I2C_ADDR, buf, sizeof(buf), 100 / portTICK_PERIOD_MS);
}

esp_err_t i2c_master_init(void) {
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_param_config(I2C_MASTER_NUM, &conf));
    return i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
}

esp_err_t bmi160_init(void) {
    ESP_ERROR_CHECK(bmi160_write_reg(0x7E, 0x15));
    vTaskDelay(pdMS_TO_TICKS(50));
    ESP_ERROR_CHECK(bmi160_write_reg(0x7E, 0x11));
    reset_angle();
    return ESP_OK;
}

float get_averaged_gyro_z(void) {
    uint8_t reg = 0x10;
    uint8_t data[2];
    esp_err_t ret = i2c_master_write_read_device(I2C_MASTER_NUM, BMI160_I2C_ADDR, &reg, 1, data, 2, 100 / portTICK_PERIOD_MS);
    if (ret != ESP_OK) return 0.0f;
    int16_t gyroZ = (data[1] << 8) | data[0];
    return gyroZ / 16.4f;
}

void reset_angle(void) {
    filteredGyroZ = 0.0f;
    integratedAngle = 0.0f;
}

void calibrate_gyro(void) {
    const int samples = 80;
    float sum = 0;
    for (int i = 0; i < samples; i++) {
        float v = get_averaged_gyro_z();
        if (i > 10) sum += v;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    gyroOffsetZ = sum / (samples - 10);
    reset_angle();
    (void)gyroOffsetZ;
}

void imu_update_global(float dt) {
    float rawZ = get_averaged_gyro_z();
    float biasErr = rawZ - gyroOffsetZ;
    if (fabsf(biasErr) < 1.5f) {
        gyroOffsetZ = 0.98f * gyroOffsetZ + 0.02f * rawZ;
    }
    filteredGyroZ = 0.5f * filteredGyroZ + 0.5f * biasErr;
    float to_integrate = (fabsf(filteredGyroZ) > 0.5f) ? filteredGyroZ : 0.0f;
    integratedAngle += to_integrate * dt;
    integratedAngle = fmodf(integratedAngle, 360.0f);
    if (integratedAngle < 0.0f) integratedAngle += 360.0f;
}
