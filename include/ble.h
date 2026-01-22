#pragma once

/**
 * @file ble.h
 * @brief BLE stack, GATT server, and connection supervision.
 */

#include <stdint.h>

/**
 * @brief Initialize BLE stack, services, and start advertising.
 */
void ble_stack_init(void);

/**
 * @brief Keep advertising active when disconnected.
 */
void ensure_advertising(void);

/**
 * @brief Check if connection is alive and enforce disconnect handling.
 */
void check_connection_alive(void);

/**
 * @brief Send notification via Nordic UART Service.
 */
void nus_notify(const uint8_t *data, uint16_t len);
