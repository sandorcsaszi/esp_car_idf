#include "state.h"
#include "config.h"

DriveMode currentMode = MODE_PROG;
bool deviceConnected = false;
bool stopRequested = false;
int gyro_log_div = 0;
float gyroOffsetZ = 0.0f;
float filteredGyroZ = 0.0f;
float integratedAngle = 0.0f;
uint64_t lastTimeMs = 0;
int straight_trim = STRAIGHT_TRIM_DEFAULT;

bool rc_active = false;
bool rc_forward = true;
bool rc_just_started = false;
int rc_speed = 0;
float rc_yaw = 0.0f;
float rc_yawInt = 0.0f;

uint16_t conn_handle = BLE_HS_CONN_HANDLE_NONE;
uint8_t own_addr_type = 0;
uint16_t nus_rx_handle = 0;
uint16_t nus_tx_handle = 0;
uint8_t conn_watchdog_div = 0;
uint64_t lastActivityMs = 0;
uint8_t conn_miss_cnt = 0;
