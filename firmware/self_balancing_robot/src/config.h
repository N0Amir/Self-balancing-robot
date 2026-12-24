#ifndef CONFIG_H
#define CONFIG_H

#define PIN_MOTOR_L_PWM 9
#define PIN_MOTOR_L_IN1 7
#define PIN_MOTOR_L_IN2 8
#define PIN_MOTOR_R_PWM 3
#define PIN_MOTOR_R_IN1 4
#define PIN_MOTOR_R_IN2 14

#define MPU6050_I2C_ADDR  0x68
#define PIN_MPU_INT 2

#define LOOP_PERIOD_MS 3U
#define LOOP_PERIOD_US (LOOP_PERIOD_MS * 1000UL)
#define LOOP_DT_S (LOOP_PERIOD_MS / 1000.0f)

#define TELEMETRY_BAUD 115200UL
#define TELEMETRY_EVERY_N_LOOPS 8U

#define GYRO_FS_SEL 1U
#define GYRO_LSB_PER_DPS 65.5f
#define ACCEL_LSB_PER_G 16384.0f
#define GYRO_CALIB_SAMPLES 500U

#define KALMAN_Q_ANGLE 0.001f
#define KALMAN_Q_BIAS 0.003f
#define KALMAN_R_MEASURE 0.30f

#define PID_KP 45.0f
#define PID_KI 0.0f
#define PID_KD 0.4f
#define PID_SETPOINT_DEG 1.6f
#define PID_OUT_MAX 245.0f
#define PID_INTEGRAL_MAX 130.0f

#define MOTOR_PWM_MAX 245
#define MOTOR_PWM_CUTOFF 3
#define MOTOR_L_DEADZONE_PWM  10 // якщо колеса стартують із паузою — підніми до 8–10
#define MOTOR_R_DEADZONE_PWM  10 // якщо колеса стартують із паузою — підніми до 8–10
#define MOTOR_L_INVERT 0
#define MOTOR_R_INVERT 1
#define MOTOR_L_TRIM_FWD 0.94f
#define MOTOR_L_TRIM_REV 0.94f
#define MOTOR_R_TRIM_FWD 1.0f
#define MOTOR_R_TRIM_REV 1.00f

#define FALL_DETECTION_ANGLE_DEG 35.0f
#define RESTART_ANGLE_DEG 5.0f
#define RESTART_HOLD_LOOPS 100U
#define IMU_MAX_ERRORS 10U
#ifndef IMU_TILT_AXIS
#define IMU_TILT_AXIS      1
#endif
#ifndef IMU_GYRO_SIGN
#define IMU_GYRO_SIGN      (1.0f)
#endif

#define IMU_ADDR           MPU6050_I2C_ADDR
#define IMU_WHO_AM_I       0x70

#define IMU_SMPLRT_DIV     4
#define IMU_DLPF_CFG       0x04
#define IMU_GYRO_CONFIG    (GYRO_FS_SEL << 3)
#define IMU_GYRO_LSB       GYRO_LSB_PER_DPS
#define IMU_ACCEL_CONFIG   0x00
#define IMU_ACCEL_LSB      ACCEL_LSB_PER_G
#define IMU_CAL_SAMPLES    GYRO_CALIB_SAMPLES

#define IMU_LOOP_DT_US     (LOOP_PERIOD_MS * 1000UL)
#define IMU_LOOP_DT_S      LOOP_DT_S

#endif