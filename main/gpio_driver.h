/**
 * @file gpio_driver.h
 * @author Ali Asghar BUndookwalla (aliasgharab53@gmail.com)
 * @brief GPIO driver - pin assignments, enums, and API
 * @version 0.1
 * @date 2026-07-14
 *
 * @copyright Copyright (c) 2026
 *
 */

#ifndef GPIO_DRIVER_H
#define GPIO_DRIVER_H

#include <stdbool.h>
#include "joystick_driver.h"

/** @brief Control modes, toggled by pressing the joystick (MODE_BUTTON). */
typedef enum {
    FLIGHT_MODE_MANUAL,
    FLIGHT_MODE_STABILIZE,
} flight_mode_t;

/**
 * @brief GPIO pin assignments for LEDs, buzzer, and buttons (all active-high outputs)
 */
#define ARMING_LED  14           ///< Lit while armed
#define MODE_LED    12           ///< Lit in STABILIZE mode
#define BUZZER      15           ///< Active buzzer
#define BUTTON      21           ///< Arm/disarm push-button, active-low
#define MODE_BUTTON JOYSTICK_SW  ///< Joystick press doubles as mode select, active-low

/**
 * @brief FreeRTOS task that processes button press events from the ISR queue
 *
 * Debounces each button separately. BUTTON toggles arming and the arming LED;
 * MODE_BUTTON toggles MANUAL/STABILIZE and the mode LED. Both beep once.
 *
 * @param[in] arg  Unused task parameter; pass NULL
 */
void button_task(void *arg);

/**
 * @brief Initialize GPIO pins for button input and LED/buzzer output
 *
 * Configures BUTTON and MODE_BUTTON with pull-ups and falling-edge
 * interrupts, drives the LEDs and buzzer low, creates the ISR event queue,
 * and attaches the shared button handler. Call before joystick_init().
 */
void gpio_init(void);

/** @brief Return the current flight mode (MANUAL at boot). */
flight_mode_t gpio_get_flight_mode(void);

/** @brief Return true while the arm button has the system armed. */
bool gpio_is_armed(void);

#endif
