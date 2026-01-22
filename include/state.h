#pragma once

/**
 * @file state.h
 * @brief Global runtime state shared across modules.
 */

#include <stdbool.h>
#include <stdint.h>

#include "host/ble_hs.h"

/**
 * @brief Drive mode for control.
 */
typedef enum { MODE_RC, MODE_PROG } DriveMode;

extern DriveMode currentMode;
extern bool deviceConnected;
extern bool stopRequested;
extern int gyro_log_div;
extern float gyroOffsetZ;
extern float filteredGyroZ;
extern float integratedAngle;
extern uint64_t lastTimeMs;
extern int straight_trim;

extern bool rc_active;
extern bool rc_forward;
extern bool rc_just_started;
extern int rc_speed;
extern float rc_yaw;
extern float rc_yawInt;

extern uint16_t conn_handle;
extern uint8_t own_addr_type;
extern uint16_t nus_rx_handle;
extern uint16_t nus_tx_handle;
extern uint8_t conn_watchdog_div;
extern uint64_t lastActivityMs;
extern uint8_t conn_miss_cnt;
