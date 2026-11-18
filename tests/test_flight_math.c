// Host tests for main/flight_math.c. Run: tests/run.sh
#include "flight_math.h"
#include "pid.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define NEAR(a, b, tol) (fabsf((a) - (b)) <= (tol))

static void test_stick_percent(void)
{
    assert(stick_percent(2900, 2900, 4095, 3) == 0);
    assert(stick_percent(4095, 2900, 4095, 3) == 100);
    assert(stick_percent(0, 2900, 4095, 3) == -100);
    assert(stick_percent(2900 + 30, 2900, 4095, 3) == 0);       // inside deadband
    assert(stick_percent(2900 - 1450, 2900, 4095, 3) == -50);   // each side scales on its own span
    assert(stick_percent(2900 + 597, 2900, 4095, 3) == 49);
}

static void test_motor_duty(void)
{
    assert(motor_duty(0.0f, 1023) == 0);
    assert(motor_duty(100.0f, 1023) == 1023);
    assert(motor_duty(-100.0f, 1023) == 1023);  // direction is the caller's job
    assert(motor_duty(250.0f, 1023) == 1023);   // clamped
    assert(motor_duty(-50.0f, 1000) == 500);
}

static void test_pid(void)
{
    pid_controller_t pid;
    pid_init(&pid, 2.0f, 0.5f, 0.3f, 20.0f, 100.0f);

    // P and D have the right signs: below setpoint pushes up, rising rate pushes down.
    assert(pid_update(&pid, 10.0f, 0.0f, 0.0f, 0.01f) > 0.0f);
    pid_reset(&pid);
    assert(pid_update(&pid, 0.0f, 0.0f, 50.0f, 0.01f) < 0.0f);

    // Saturated output is clamped and does not wind up the integrator.
    pid_reset(&pid);
    for (int i = 0; i < 1000; i++) {
        assert(pid_update(&pid, 90.0f, 0.0f, 0.0f, 0.01f) == 100.0f);
    }
    assert(pid.integral == 0.0f);

    // Unsaturated, the I term grows but stops at integral_limit.
    pid_reset(&pid);
    for (int i = 0; i < 10000; i++) {
        pid_update(&pid, 5.0f, 0.0f, 0.0f, 0.01f);
    }
    assert(NEAR(pid.ki * pid.integral, 20.0f, 0.01f));
}

static void test_attitude(void)
{
    imu_attitude_t att = {0};
    imu_data_t level = {.accel_z = 1.0f};
    assert(imu_update_attitude(&level, 0.01f, &att) == ESP_OK && att.initialized);
    assert(NEAR(att.roll_deg, 0.0f, 0.01f) && NEAR(att.pitch_deg, 0.0f, 0.01f));

    // Held at 30 deg roll, the filter converges to the accelerometer angle.
    imu_data_t rolled = {.accel_y = 0.5f, .accel_z = 0.866f};
    for (int i = 0; i < 500; i++) {
        imu_update_attitude(&rolled, 0.01f, &att);
    }
    assert(NEAR(att.roll_deg, 30.0f, 0.1f));

    // Yaw wraps into (-180, 180].
    imu_data_t spin = {.accel_z = 1.0f, .gyro_z = 100.0f};
    for (int i = 0; i < 200; i++) {
        imu_update_attitude(&spin, 0.01f, &att);
    }
    assert(att.yaw_deg > -180.0f && att.yaw_deg <= 180.0f && NEAR(att.yaw_deg, -160.0f, 0.5f));

    assert(imu_update_attitude(&level, 0.0f, &att) == ESP_ERR_INVALID_ARG);
    assert(imu_update_attitude(&level, 0.5f, &att) == ESP_ERR_INVALID_ARG);
    assert(imu_update_attitude(NULL, 0.01f, &att) == ESP_ERR_INVALID_ARG);
}

/**
 * Closed-loop step on a nominal single-axis test arm, with the firmware's gains
 * and 100 Hz loop: angle'' = ACCEL_PER_PCT * u - DRAG * angle'.
 *
 * shortcut: the plant constants are a guess for a small hinged arm; re-fit them
 * from a logged step on the real rig before trusting the numbers.
 */
#define ACCEL_PER_PCT 4.0f  // deg/s^2 per percent of output
#define DRAG 0.5f           // 1/s

static void step_response(float setpoint, float *overshoot_pct, float *settle_s, float *final_err)
{
    pid_controller_t pid;
    pid_init(&pid, PID_ANGLE_KP, PID_ANGLE_KI, PID_ANGLE_KD, PID_INTEGRAL_LIMIT, PID_OUTPUT_LIMIT);
    float angle = 0.0f, rate = 0.0f, peak = 0.0f, dt = 0.01f;
    *settle_s = 0.0f;
    for (int i = 0; i < 1000; i++) {  // 10 s
        float u = pid_update(&pid, setpoint, angle, rate, dt);
        rate += (ACCEL_PER_PCT * u - DRAG * rate) * dt;
        angle += rate * dt;
        peak = fmaxf(peak, angle);
        if (fabsf(angle - setpoint) > 0.05f * setpoint) {
            *settle_s = (i + 1) * dt;  // last time outside the 5% band
        }
    }
    *overshoot_pct = (peak - setpoint) / setpoint * 100.0f;
    *final_err = fabsf(angle - setpoint);
}

static void test_closed_loop(void)
{
    float overshoot, settle, err;
    step_response(20.0f, &overshoot, &settle, &err);
    printf("  20 deg step: overshoot %.1f%%, 5%% settle %.2f s, final error %.3f deg\n",
           overshoot, settle, err);
    fflush(stdout);
    assert(overshoot < 10.0f && settle < 2.0f && err < 0.25f);
}

int main(void)
{
    test_stick_percent();
    test_motor_duty();
    test_pid();
    test_attitude();
    test_closed_loop();
    puts("flight_math: all tests passed");
    return 0;
}
