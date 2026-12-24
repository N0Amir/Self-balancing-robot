#ifndef I2C_HAL_H
#define I2C_HAL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void    I2C_HalInit(void);
uint8_t I2C_HalWriteReg(uint8_t addr, uint8_t reg, uint8_t value);
uint8_t I2C_HalReadRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len);
void    I2C_HalDelayMs(uint16_t ms);

#ifdef __cplusplus
}
#endif

#endif
