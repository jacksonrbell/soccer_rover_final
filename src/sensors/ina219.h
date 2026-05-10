#pragma once
#include <stdint.h>
#include "tuning.h"
#include "tca9548a.h"

class INA219 {
    public:
        INA219(uint8_t channel);
        void init();
        float getCurrent();

    private:
        uint8_t _channel;
        void writeRegister(uint8_t reg, uint16_t val);
        int16_t readRegister(uint8_t reg);
};
