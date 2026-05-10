#include "tcs34725.h"
#include "pico/stdlib.h"
#include "tuning.h"
#include <cmath>

void TCS34725::init() {
    tca_select_channel(COLOR_CHANNEL);

    // power on
    write8(Reg::ENABLE, (uint8_t)Mask::ENABLE_PON);
    sleep_ms(3);

    // enable RGBC
    write8(Reg::ENABLE, (uint8_t)Mask::ENABLE_PON | (uint8_t)Mask::ENABLE_AEN);

    // integration time ~50ms, gain x4
    write8(Reg::ATIME, 0xEB);
    write8(Reg::CONTROL, 0x01);
}

TCS34725::Color TCS34725::getColor() {
    tca_select_channel(COLOR_CHANNEL);

    // wait for sample ready
    uint32_t timeout = 0;
    while (!(read8(Reg::STATUS) & (uint8_t)Mask::STATUS_AINT) && timeout < 500) {
        sleep_ms(1);
        timeout++;
    }

    RawData data;
    update(data);

    Color clr;
    if (data.c == 0) {
        clr.r = clr.g = clr.b = 0.f;
    } else {
        clr.r = powf((float)data.r / (float)data.c, _scaling) * 255.f;
        clr.g = powf((float)data.g / (float)data.c, _scaling) * 255.f;
        clr.b = powf((float)data.b / (float)data.c, _scaling) * 255.f;
        if (clr.r > 255.f) clr.r = 255.f;
        if (clr.g > 255.f) clr.g = 255.f;
        if (clr.b > 255.f) clr.b = 255.f;
    }
    return clr;
}

void TCS34725::write8(Reg reg, uint8_t value) {
    uint8_t buf[2] = { (uint8_t)(COMMAND_BIT | (uint8_t)reg), value };
    i2c_write_blocking(I2C_BUS, I2C_ADDR, buf, 2, false);
}

uint8_t TCS34725::read8(Reg reg) {
    uint8_t cmd = COMMAND_BIT | (uint8_t)reg;
    i2c_write_blocking(I2C_BUS, I2C_ADDR, &cmd, 1, true);
    uint8_t val = 0;
    i2c_read_blocking(I2C_BUS, I2C_ADDR, &val, 1, false);
    return val;
}

void TCS34725::update(RawData& data) {
    uint8_t cmd = COMMAND_BIT | (uint8_t)Reg::CDATAL;
    i2c_write_blocking(I2C_BUS, I2C_ADDR, &cmd, 1, true);
    i2c_read_blocking(I2C_BUS, I2C_ADDR, data.raw, 8, false);
}

TCS34725::DetectedColor TCS34725::detectColor() {
    Color clr = getColor();

    if (clr.r > COLOR_RED_R_MIN && clr.g < COLOR_RED_G_MAX && clr.b < COLOR_RED_B_MAX)
        return DetectedColor::RED;

    if (clr.b > COLOR_BLUE_B_MIN && clr.r < COLOR_BLUE_R_MAX && clr.g < COLOR_BLUE_G_MAX)
        return DetectedColor::BLUE;

    if (clr.g > COLOR_GREEN_G_MIN && clr.r < COLOR_GREEN_R_MAX && clr.b < COLOR_GREEN_B_MAX)
        return DetectedColor::GREEN;

    return DetectedColor::UNKNOWN;
}
