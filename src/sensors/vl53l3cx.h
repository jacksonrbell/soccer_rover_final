#pragma once

#include <stdint.h>
#include "vl53lx_api.h"

class VL53L3CX {
    public:
        VL53L3CX(uint8_t channel);
        void init();
        bool     isDataReady();
        uint16_t getDistance();
    private:
        uint8_t _channel;
        VL53LX_Dev_t _dev;
};