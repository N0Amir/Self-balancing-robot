#include <math.h>
#include <stddef.h>
#include "imu.h"
#include "../hal/i2c_hal.h"

#ifdef __AVR__
#ifndef atan2f
#define atan2f atan2
#endif
#endif

#define REG_SMPLRT_DIV      0x19
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_ACCEL_CONFIG    0x1C
#define REG_ACCEL_CONFIG2   0x1D
#define REG_ACCEL_XOUT_H    0x3B
#define REG_PWR_MGMT_1      0x6B
#define REG_WHO_AM_I        0x75

#define RAD_TO_DEG_F        57.2957795f

static float gyro_offset = 0.0f;

static int16_t tilt_gyro_raw(const imu_raw_t *r)
{
#if IMU_TILT_AXIS == 0
    return r->gyro.x;
#else
    return r->gyro.y;
#endif
}

static int16_t be16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static status_t write_reg(uint8_t reg, uint8_t value)
{
    return I2C_HalWriteReg(IMU_ADDR, reg, value) == 0 ? STATUS_OK : STATUS_ERROR;
}

status_t IMU_ReadWhoAmI(uint8_t *id)
{
    if (id == NULL) {
        return STATUS_INVALID_ARG;
    }
    return I2C_HalReadRegs(IMU_ADDR, REG_WHO_AM_I, id, 1) == 0 ? STATUS_OK : STATUS_ERROR;
}

status_t IMU_Init(void)
{
    uint8_t id = 0;
    status_t st;

    I2C_HalInit();
    I2C_HalDelayMs(100);

    st = IMU_ReadWhoAmI(&id);
    if (st != STATUS_OK) return st;
    if (id != IMU_WHO_AM_I) return STATUS_ERROR;

    st = write_reg(REG_PWR_MGMT_1, 0x01);
    if (st != STATUS_OK) return st;
    I2C_HalDelayMs(10);

    st = write_reg(REG_CONFIG, IMU_DLPF_CFG);
    if (st != STATUS_OK) return st;
    st = write_reg(REG_SMPLRT_DIV, IMU_SMPLRT_DIV);
    if (st != STATUS_OK) return st;
    st = write_reg(REG_GYRO_CONFIG, IMU_GYRO_CONFIG);
    if (st != STATUS_OK) return st;
    st = write_reg(REG_ACCEL_CONFIG, IMU_ACCEL_CONFIG);
    if (st != STATUS_OK) return st;
    st = write_reg(REG_ACCEL_CONFIG2, (uint8_t)(IMU_DLPF_CFG & 0x07));
    if (st != STATUS_OK) return st;

    gyro_offset = 0.0f;
    return STATUS_OK;
}

status_t IMU_ReadRaw(imu_raw_t *raw)
{
    uint8_t b[14];

    if (raw == NULL) {
        return STATUS_INVALID_ARG;
    }
    if (I2C_HalReadRegs(IMU_ADDR, REG_ACCEL_XOUT_H, b, 14) != 0) {
        return STATUS_ERROR;
    }

    raw->accel.x = be16(&b[0]);
    raw->accel.y = be16(&b[2]);
    raw->accel.z = be16(&b[4]);

    raw->temp = be16(&b[6]);

    raw->gyro.x = be16(&b[8]);
    raw->gyro.y = be16(&b[10]);
    raw->gyro.z = be16(&b[12]);
    return STATUS_OK;
}

status_t IMU_CalibrateGyro(uint16_t samples)
{
    imu_raw_t r;
    float sum = 0.0f;
    uint16_t n = 0;
    uint16_t i;

    if (samples == 0) {
        return STATUS_INVALID_ARG;
    }

    for (i = 0; i < samples; i++) {
        if (IMU_ReadRaw(&r) == STATUS_OK) {
            sum += (float)tilt_gyro_raw(&r);
            n++;
        }
        I2C_HalDelayMs(3);
    }
    if (n == 0) {
        return STATUS_ERROR;
    }

    gyro_offset = sum / (float)n;
    return STATUS_OK;
}

status_t IMU_Read(imu_sample_t *out)
{
    imu_raw_t r;
    status_t st;

    if (out == NULL) {
        return STATUS_INVALID_ARG;
    }
    st = IMU_ReadRaw(&r);
    if (st != STATUS_OK) {
        return st;
    }

#if IMU_TILT_AXIS == 0
    out->acc_angle = atan2f((float)r.accel.y, (float)r.accel.z) * RAD_TO_DEG_F;
#else
    out->acc_angle = atan2f(-(float)r.accel.x, (float)r.accel.z) * RAD_TO_DEG_F;
#endif
    out->gyro_rate = IMU_GYRO_SIGN * ((float)tilt_gyro_raw(&r) - gyro_offset) / IMU_GYRO_LSB;
    return STATUS_OK;
}