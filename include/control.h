#pragma once

/**
 * @file control.h
 * @brief Motion control routines.
 */

#include <stdbool.h>

/**
 * @brief Extract speed from command string.
 */
int extract_speed(const char *val, int def);

/**
 * @brief Execute a 90-degree turn.
 *
 * @param clockwise True for right turn, false for left.
 */
void turn90(bool clockwise);

/**
 * @brief Drive straight for a duration with gyro stabilization.
 */
void go_straight(bool forward, int durationMs);

/**
 * @brief Execute a semicolon-delimited program sequence.
 */
void execute_program(const char *seq);

/**
 * @brief Set RC motion command (F/B/S).
 */
void rc_set_motion(char cmd, int speed);

/**
 * @brief Update RC straight-line stabilization.
 *
 * @param dt Seconds since last update.
 */
void rc_update(float dt);
