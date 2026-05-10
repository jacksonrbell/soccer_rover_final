#include "ina219.h"
#include "hardware/i2c.h"
#include "pico/stdlib.h"

INA219::INA219(uint8_t channel) {
    _channel = channel;
}

void INA219::writeRegister(uint8_t reg, uint16_t val) {
    uint8_t buf[3] = {
        reg, 
        (uint8_t)(val >> 8),
        (uint8_t)(val & 0xFF)
    };

    i2c_write_blocking(I2C_BUS, INA219_ADDR, buf, 3, false);
}

int16_t INA219::readRegister(uint8_t reg) {
    uint8_t buf[2];
    i2c_write_blocking(I2C_BUS, INA219_ADDR, &reg, 1, true);
    i2c_read_blocking(I2C_BUS, INA219_ADDR, buf, 2, false);

    return (int16_t)((buf[0] << 8) | buf[1]);
}

void INA219::init() {
    tca_select_channel(_channel);
    writeRegister(INA219_REG_CONFIG, 0x399F);
    writeRegister(INA219_REG_CALIBRATION, INA219_CALIBRATION_VAL);
}

float INA219::getCurrent() {
    tca_select_channel(_channel);
    int16_t raw = readRegister(INA219_REG_CURRENT);

    return raw * INA219_CURRENT_LSB_MA;
}