#pragma once
#include <stdint.h>
#include "hardware/i2c.h"
#include "tuning.h"
#include "tca9548a.h"

class TCS34725 {
public:
    struct Color { float r, g, b; };

    enum class DetectedColor {
        RED,
        BLUE,
        GREEN,
        WHITE,
        BLACK,
        UNKNOWN
    };

    void init();
    Color getColor();
    DetectedColor detectColor();

private:
    static constexpr uint8_t I2C_ADDR    = 0x29;
    static constexpr uint8_t COMMAND_BIT = 0x80;

    enum class Reg : uint8_t {
        ENABLE  = 0x00,
        ATIME   = 0x01,
        CONTROL = 0x0F,
        ID      = 0x12,
        STATUS  = 0x13,
        CDATAL  = 0x14,
        RDATAL  = 0x16,
        GDATAL  = 0x18,
        BDATAL  = 0x1A,
    };

    enum class Mask : uint8_t {
        ENABLE_AEN    = 0x02,
        ENABLE_PON    = 0x01,
        STATUS_AINT   = 0x10,
    };

    union RawData {
        struct { uint16_t c, r, g, b; };
        uint8_t raw[8];
    };

    void    write8(Reg reg, uint8_t value);
    uint8_t read8(Reg reg);
    void    update(RawData& data);
    void    clearInterrupt();

    float _scaling {2.5f};
};
