#include "control.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "ble.h"
#include "imu.h"
#include "motor.h"
#include "state.h"

static const float RC_KP = 6.0f;
static const float RC_KI = 0.08f;
static const int RC_CORR_LIMIT = 100;
static const float RC_RATE_DEADBAND = 0.2f;

int extract_speed(const char *val, int def) {
    int s = def;
    if (val && strlen(val) > 1) {
        int v = atoi(val + 1);
        if (v > 0) s = v;
    }
    if (s < 0) s = -s;
    if (s > 255) s = 255;
    return s;
}

void turn90(bool clockwise) {
    // Relative 90° turn using local integrated angle to avoid interference from main loop.
    calibrate_gyro();
    const float desiredSign = clockwise ? 1.0f : -1.0f;
    const float target = 91.0f * desiredSign; // compensate early stop
    const float hysteresis = 2.0f;
    const float Kp = 3.0f;
    const float Kd = 0.8f; // rate damping to reduce oscillation
    const int maxSpeed = 170;
    const int settleNeeded = 3;
    const uint32_t maxTimeMs = 2000;
    float turnAngle = 0.0f;
    float gyroSign = 1.0f;
    bool gyroSignSet = false;
    int settled = 0;
    int endAssistTick = 0;

    uint64_t last = esp_timer_get_time() / 1000;
    uint64_t started = last;

    while (1) {
        if (stopRequested || !deviceConnected) {
            stop_all();
            return;
        }
        check_connection_alive();
        ensure_advertising();
        uint64_t now = esp_timer_get_time() / 1000;
        float dt = (now - last) / 1000.0f;
        last = now;

        float rawZ = get_averaged_gyro_z();
        filteredGyroZ = 0.5f * filteredGyroZ + 0.5f * (rawZ - gyroOffsetZ);
        float rate = rawZ - gyroOffsetZ;
        if (fabsf(rate) < 0.2f) rate = 0.0f;
        if (!gyroSignSet && fabsf(rate) > 2.0f) {
            gyroSign = desiredSign * (rate > 0.0f ? 1.0f : -1.0f);
            gyroSignSet = true;
        }
        float effectiveRate = rate * gyroSign;
        float effectiveFilt = filteredGyroZ * gyroSign;
        turnAngle += effectiveRate * dt;

        float diff = target - turnAngle;
        float adiff = fabsf(diff);

        // PD control (no integral): reduces overshoot and back-and-forth.
        float u = (Kp * diff) - (Kd * effectiveFilt);

        bool fine = (adiff < 25.0f);
        int minSpeed = fine ? 32 : 55;
        int localMax = fine ? 110 : maxSpeed;
        if (adiff < 8.0f) { localMax = 80; minSpeed = 28; }

        // Stop when we're close and rotation is slow.
        if (adiff < hysteresis && fabsf(filteredGyroZ) < 0.6f) {
            settled++;
            motor_control(0, 0);
            if (settled >= settleNeeded) break;
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        settled = 0;

        if ((now - started) > maxTimeMs) {
            motor_control(0, 0);
            break;
        }

        int speed = (int)u;
        // Never reverse during turn to avoid oscillation.
        if (speed * desiredSign < 0) speed = 0;
        if (speed > localMax) speed = localMax;
        if (speed < -localMax) speed = -localMax;
        if (speed > 0 && speed < minSpeed) speed = minSpeed;
        if (speed < 0 && speed > -minSpeed) speed = -minSpeed;
        if (adiff < 1.0f) {
            // Near the end: keep strong outer wheel, pulse inner wheel briefly for extra torque.
            int endMax = maxSpeed;
            int endMin = minSpeed + 10;
            int boosted = (int)(speed * 2.7f);
            if (boosted > endMax) boosted = endMax;
            if (boosted < -endMax) boosted = -endMax;
            if (boosted > 0 && boosted < endMin) boosted = endMin;
            if (boosted < 0 && boosted > -endMin) boosted = -endMin;
            int assist = boosted;
            if (assist > endMax) assist = endMax;
            if (assist < -endMax) assist = -endMax;
            if (assist > 0 && assist < endMin) assist = endMin;
            if (assist < 0 && assist > -endMin) assist = -endMin;
            int inner = ((endAssistTick++ % 3) == 0) ? -assist : 0; // inner wheel on briefly
            if (desiredSign > 0) {
                motor_control(boosted, inner);
            } else {
                motor_control(-inner, -boosted);
            }
        } else {
            motor_control(speed, -speed);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void go_straight(bool forward, int durationMs) {
    calibrate_gyro();
    float yaw = 0.0f;
    float yawInt = 0.0f;
    uint64_t start = esp_timer_get_time() / 1000;
    uint64_t last = start;
    while ((esp_timer_get_time() / 1000 - start) < (uint64_t)durationMs) {
        check_connection_alive();
        ensure_advertising();
        if (currentMode == MODE_RC || stopRequested || !deviceConnected) {
            stop_all();
            return;
        }
        uint64_t now = esp_timer_get_time() / 1000;
        float dt = (now - last) / 1000.0f;
        last = now;
        float rawZ = get_averaged_gyro_z();
        float biasErr = rawZ - gyroOffsetZ;
        if (fabsf(biasErr) < 1.5f) {
            gyroOffsetZ = 0.98f * gyroOffsetZ + 0.02f * rawZ;
        }
        filteredGyroZ = 0.5f * filteredGyroZ + 0.5f * biasErr;
        float rate = filteredGyroZ;
        if (fabsf(rate) < RC_RATE_DEADBAND) rate = 0.0f;
        yaw += rate * dt;
        float error = yaw;
        yawInt += error * dt;
        if (yawInt > 40.0f) yawInt = 40.0f;
        if (yawInt < -40.0f) yawInt = -40.0f;
        int correction = (int)((RC_KP + 1.0f) * error + (RC_KI + 0.02f) * yawInt);
        if (correction > (RC_CORR_LIMIT + 20)) correction = (RC_CORR_LIMIT + 20);
        if (correction < -(RC_CORR_LIMIT + 20)) correction = -(RC_CORR_LIMIT + 20);
        int base = 150;
        if (forward) {
            motor_control(base + correction, base - correction);
        } else {
            motor_control(-(base - correction), -(base + correction));
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    motor_control(0, 0);
}

void rc_set_motion(char cmd, int speed) {
    if (cmd == 'S') {
        rc_active = false;
        rc_speed = 0;
        rc_yaw = 0.0f;
        rc_yawInt = 0.0f;
        stop_all();
        return;
    }

    if (cmd == 'F' || cmd == 'B') {
        rc_active = true;
        rc_forward = (cmd == 'F');
        rc_speed = speed;
        rc_yaw = 0.0f;
        rc_yawInt = 0.0f;
        rc_just_started = true;
        return;
    }
}

void rc_update(float dt) {
    if (!rc_active || currentMode != MODE_RC || stopRequested || !deviceConnected) return;

    float rate = filteredGyroZ;
    if (fabsf(rate) < RC_RATE_DEADBAND) rate = 0.0f;
    rc_yaw += rate * dt;
    float error = -rc_yaw;
    rc_yawInt += error * dt;
    if (rc_yawInt > 40.0f) rc_yawInt = 40.0f;
    if (rc_yawInt < -40.0f) rc_yawInt = -40.0f;

    int correction = (int)(RC_KP * error + RC_KI * rc_yawInt);
    if (correction > RC_CORR_LIMIT) correction = RC_CORR_LIMIT;
    if (correction < -RC_CORR_LIMIT) correction = -RC_CORR_LIMIT;

    int base = rc_speed;
    if (base < 0) base = -base;
    if (base > 255) base = 255;

    int left;
    int right;
    if (rc_forward) {
        left = base + correction;
        right = base - correction;
    } else {
        left = -(base - correction);
        right = -(base + correction);
    }

    if (rc_just_started) {
        motor_control_soft(left, right);
        rc_just_started = false;
    } else {
        motor_control(left, right);
    }
}

void execute_program(const char *seq) {
    char buf[64];
    strncpy(buf, seq, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';
    char *token = strtok(buf, ";");
    while (token) {
        if (currentMode == MODE_RC || stopRequested || !deviceConnected) {
            stop_all();
            return;
        }
        check_connection_alive();
        ensure_advertising();
        char action = token[0];
        int val = atoi(&token[1]);
        if (action == 'F') {
            go_straight(true, val);
        } else if (action == 'B') {
            go_straight(false, val);
        } else if (action == 'L') {
            stop_all();
            vTaskDelay(pdMS_TO_TICKS(120));
            reset_angle();
            calibrate_gyro();
            turn90(true);
        } else if (action == 'R') {
            stop_all();
            vTaskDelay(pdMS_TO_TICKS(120));
            reset_angle();
            calibrate_gyro();
            turn90(false);
        }
        motor_control(0, 0);
        vTaskDelay(pdMS_TO_TICKS(200));
        if (stopRequested || !deviceConnected) {
            stop_all();
            return;
        }
        token = strtok(NULL, ";");
    }
}
