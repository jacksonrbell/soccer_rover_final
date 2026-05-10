#pragma once
#include <stdint.h>
#include "tuning.h" 

class Encoder {
    public:
        Encoder(uint8_t pin);
        void init();
        void pulse();           // called by interrupt handler
        int32_t getCount();
        float getDistance();
        void reset();

    private:
        uint8_t _pin;
        volatile int32_t _count;
        volatile uint64_t _lastPulseUs;
};