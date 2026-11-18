/**
 * @file pid.h
 * @author Ali Asghar BUndookwalla (aliasgharab53@gmail.com)
 * @brief PID controller, stabilization task, and motor mixing (Milestones 7-8)
 * @version 0.1
 * @date 2026-10-02
 *
 * @copyright Copyright (c) 2026
 *
 */

#ifndef PID_H
#define PID_H

#include <stdbool.h>
#include <stdint.h>
#include "flight_math.h"

/**
 * @brief Stabilization limits and starting gains
 *
 * Output units are percent of motor authority (-100..100). The gains are
 * tuned in simulation (tests/test_flight_math.c, nominal test-arm model: ~5%
 * overshoot, <2 s settle). Re-check on the real rig: P first, then D, then I.
 */
#define PID_MAX_ANGLE_DEG 30.0f      ///< Full stick deflection commands this roll/pitch angle
#define PID_OUTPUT_LIMIT 100.0f      ///< Clamp on each axis output, percent
#define PID_INTEGRAL_LIMIT 20.0f     ///< Clamp on the I-term contribution, percent
#define PID_ANGLE_KP 4.0f            ///< Percent per degree of angle error
#define PID_ANGLE_KI 0.1f            ///< Percent per degree-second of accumulated error
#define PID_ANGLE_KD 1.25f           ///< Percent per deg/s of angular rate
#define PID_YAW_RATE_KP 0.5f         ///< Percent per deg/s of yaw-rate error
#define PID_YAW_RATE_KI 0.1f         ///< Percent per degree of accumulated yaw-rate error

/** @brief Latest controller result published by pid_task. */
typedef struct {
    float roll;                ///< Roll correction, percent
    float pitch;               ///< Pitch correction, percent
    float yaw;                 ///< Yaw correction, percent
    float motor;               ///< Motor command sent to motor_set(), percent
    float roll_setpoint_deg;   ///< Commanded roll angle from the joystick
    float pitch_setpoint_deg;  ///< Commanded pitch angle from the joystick
    bool active;               ///< True only while armed with fresh IMU data
    int64_t timestamp_us;      ///< esp_timer_get_time() when the output was computed
} pid_output_t;

/**
 * @brief Create the output mailbox; call once before starting pid_task
 * @return true on success
 */
bool pid_task_init(void);

/**
 * @brief Copy the most recent output published by pid_task
 * @param[out] output  Latest published output
 * @return true if an output has been published since boot
 */
bool pid_get_latest(pid_output_t *output);

/**
 * @brief Stabilization task, woken by imu_task after every IMU sample
 *
 * While armed: joystick X/Y set the roll/pitch angle (+-PID_MAX_ANGLE_DEG) and
 * yaw holds zero rotation rate. The motor follows stick X in MANUAL and the
 * roll output in STABILIZE. While disarmed or with no IMU data for 50 ms the
 * integrators reset, every output is zero, and the motor stops.
 *
 * @param[in] pvParameters  Unused task parameter (pass NULL)
 */
void pid_task(void *pvParameters);

#endif
