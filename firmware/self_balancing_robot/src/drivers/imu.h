#ifndef IMU_H
#define IMU_H

#include <stdint.h>
#include "../common_types.h"
#include "../config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float acc_angle;
    float gyro_rate;
} imu_sample_t;

status_t IMU_Init(void);

status_t IMU_ReadWhoAmI(uint8_t *id);

status_t IMU_ReadRaw(imu_raw_t *raw);

status_t IMU_CalibrateGyro(uint16_t samples);

status_t IMU_Read(imu_sample_t *out);

#ifdef __cplusplus
}
#endif

#endif
