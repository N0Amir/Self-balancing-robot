#ifdef ARDUINO

#include <Arduino.h>
#include <Wire.h>
#include "i2c_hal.h"

extern "C" {

void I2C_HalInit(void)
{
    Wire.begin();
    Wire.setClock(400000);
#ifdef WIRE_HAS_TIMEOUT
    Wire.setWireTimeout(3000, true);
#endif
}

uint8_t I2C_HalWriteReg(uint8_t addr, uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission();
}

uint8_t I2C_HalReadRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;

    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        return 1;
    }
    if (Wire.requestFrom(addr, len) != len) {
        return 2;
    }
    for (i = 0; i < len; i++) {
        buf[i] = (uint8_t)Wire.read();
    }
    return 0;
}

void I2C_HalDelayMs(uint16_t ms)
{
    delay(ms);
}

}

#endif
