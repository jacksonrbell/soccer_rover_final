#pragma once
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include <cstdint>

#define TCRT5000_LIB_VERSION "0.1.0"

class TCRT5000 {
    public: 
        TCRT5000(uint8_t pin);
        void init();
        int read();
        bool onLine();

    private:
        uint8_t _pin;
        uint8_t _adcChannel;
};
