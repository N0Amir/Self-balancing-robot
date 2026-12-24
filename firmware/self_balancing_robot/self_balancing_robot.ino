#include <Arduino.h>
#include <stdint.h>
#include <stdio.h>
#include "src/config.h"
#include "src/common_types.h"
#include "src/drivers/uart.h"
#include "src/drivers/imu.h"
#include "src/control/kalman.h"
#include "src/control/pid.h"
#include "src/drivers/motors.h"
#include "src/drivers/telemetry.h"
#define ENABLE_TELEMETRY 0

static robot_t     robot;
#if ENABLE_TELEMETRY
static telemetry_t tlm;
#endif
static char        line[TELEMETRY_LINE_MAX];

static uint8_t  imu_errors   = 0U;
static uint16_t upright_hold = 0U;
static uint32_t last_loop_us = 0U;

static float abs_f(float x)
{
    return (x < 0.0f) ? -x : x;
}

static void motors_off(void)
{
    robot.motor_cmd.left_pwm  = 0;
    robot.motor_cmd.right_pwm = 0;
    Motors_Stop();
}

static void enter_fault(const char *reason)
{
    motors_off();
    robot.state = ROBOT_STATE_FAULT;
    uart_print("# FAULT: ");
    uart_print(reason);
    uart_print("\r\n");
}

static void enter_fallen(void)
{
    motors_off();
    PID_Reset(&robot.pid);
    upright_hold = 0U;
    robot.state = ROBOT_STATE_FALLEN;
}

static void enter_balancing(void)
{
    PID_Reset(&robot.pid);
    robot.state = ROBOT_STATE_BALANCING;
}

void setup(void)
{
    imu_sample_t s;

    robot.state = ROBOT_STATE_INIT;

    uart_init(TELEMETRY_BAUD);
#if ENABLE_TELEMETRY
    uart_print("# balancer start\r\n");
#endif

    Motors_Init();
    motors_off();

    if (IMU_Init() != STATUS_OK) {
        uint8_t who = 0;
        status_t wst = IMU_ReadWhoAmI(&who);

        enter_fault("IMU init (check wiring / address)");
        snprintf(line, sizeof(line), "# wst=%d who=0x%02X\r\n", (int)wst, who);
        uart_print(line);
        return;
    }

    robot.state = ROBOT_STATE_CALIBRATING;
#if ENABLE_TELEMETRY
    uart_print("# calibrating gyro, keep robot still\r\n");
#endif
    if (IMU_CalibrateGyro(GYRO_CALIB_SAMPLES) != STATUS_OK) {
        enter_fault("gyro calibration");
        return;
    }

    kalman_init(&robot.kalman);
    if (IMU_Read(&s) != STATUS_OK) {
        enter_fault("first IMU read");
        return;
    }
    kalman_set_angle(&robot.kalman, s.acc_angle);

    PID_Init(&robot.pid, PID_KP, PID_KI, PID_KD,
             PID_INTEGRAL_MAX, PID_OUT_MAX);

#if ENABLE_TELEMETRY
    telemetry_init(&tlm);
    if (telemetry_format_header(line, sizeof line) > 0U) {
        uart_print(line);
    }
#endif

    if (abs_f(s.acc_angle - PID_SETPOINT_DEG) > FALL_DETECTION_ANGLE_DEG) {
        enter_fallen();
    } else {
        enter_balancing();
    }

    robot.last_loop_ms = millis();
    last_loop_us = micros();
}

void loop(void)
{
    imu_sample_t s;
    float angle;
    float pid_out = 0.0f;
    float dt;
    uint32_t now_us = micros();
    uint32_t elapsed_us = (uint32_t)(now_us - last_loop_us);

    if (elapsed_us < LOOP_PERIOD_US) {
        return;
    }
    dt = (float)elapsed_us * 1e-6f;
    last_loop_us = now_us;

    if (robot.state == ROBOT_STATE_FAULT) {
        motors_off();
        return;
    }

    if (IMU_Read(&s) != STATUS_OK) {
        motors_off();
        imu_errors++;
        if (imu_errors >= IMU_MAX_ERRORS) {
            enter_fault("IMU read");
        }
        return;
    }
    imu_errors = 0U;

    angle = kalman_get_angle(&robot.kalman, s.acc_angle, s.gyro_rate, dt);

    switch (robot.state) {
    case ROBOT_STATE_BALANCING:
        if (abs_f(angle - PID_SETPOINT_DEG) > FALL_DETECTION_ANGLE_DEG) {
            enter_fallen();
            break;
        }
        pid_out = PID_Compute(&robot.pid, PID_SETPOINT_DEG,
                              angle, kalman_get_rate(&robot.kalman), dt);
        robot.motor_cmd.left_pwm  = (int16_t)pid_out;
        robot.motor_cmd.right_pwm = (int16_t)pid_out;
        Motors_Apply(&robot.motor_cmd);
        break;

    case ROBOT_STATE_FALLEN:
        motors_off();
        if (abs_f(angle - PID_SETPOINT_DEG) < RESTART_ANGLE_DEG) {
            upright_hold++;
            if (upright_hold >= RESTART_HOLD_LOOPS) {
                enter_balancing();
            }
        } else {
            upright_hold = 0U;
        }
        break;

    default:
        motors_off();
        break;
    }

#if ENABLE_TELEMETRY
    if (telemetry_tick(&tlm)) {
        tlm.timestamp_ms     = millis();
        tlm.angle_kalman_deg = angle;
        tlm.gyro_rate_dps    = s.gyro_rate;
        tlm.pid_output       = pid_out;
        tlm.state            = robot.state;
        if (telemetry_format_record(&tlm, line, sizeof line) > 0U) {
            uart_print(line);
        }
    }
#endif
}