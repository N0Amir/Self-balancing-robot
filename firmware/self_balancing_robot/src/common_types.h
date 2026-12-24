#ifndef COMMON_TYPES_H
#define COMMON_TYPES_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    STATUS_OK = 0,
    STATUS_ERROR,
    STATUS_TIMEOUT,
    STATUS_INVALID_ARG,
    STATUS_NOT_READY
} status_t;


typedef enum {
    ROBOT_STATE_INIT = 0,
    ROBOT_STATE_CALIBRATING,
    ROBOT_STATE_BALANCING,
    ROBOT_STATE_FALLEN,
    ROBOT_STATE_FAULT
} robot_state_t;

typedef struct {
    float x;
    float y;
    float z;
} vec3f_t;

typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} vec3i16_t;


typedef struct {
    vec3i16_t accel;
    vec3i16_t gyro;
    int16_t   temp;
} imu_raw_t;

typedef struct {
    vec3f_t accel_g;
    vec3f_t gyro_dps;
    float   temp_c;
} imu_data_t;

typedef struct {
    vec3f_t gyro_bias_dps;
    bool    calibrated;
} imu_calib_t;

/* ---------- Фільтр Калмана (кут + зміщення гіроскопа) ---------- */
typedef struct {
    float q_angle;
    float q_bias;
    float r_measure;
    float angle;
    float bias;
    float rate;
    float covariance[2][2];
} kalman_t;

/* ---------- PID-регулятор ---------- */
typedef struct {
    float kp;
    float ki;
    float kd;
    float setpoint;
    float integral;
    float prev_error;
    float out_min;
    float out_max;
    float integral_max;
} pid_ctrl_t;

/* ---------- Мотори ---------- */
typedef struct {
    int16_t left_pwm;
    int16_t right_pwm;
} motor_cmd_t;


typedef struct {
    robot_state_t state;
    imu_raw_t     imu_raw;
    imu_data_t    imu;
    imu_calib_t   imu_calib;
    kalman_t      kalman;
    pid_ctrl_t    pid;
    motor_cmd_t   motor_cmd;
    uint32_t      last_loop_ms;
    uint32_t      last_telemetry_ms;
} robot_t;

#ifdef __cplusplus
}
#endif

#endif 
