#pragma once
#include <stdint.h>
#include "tuning.h"

class Servo {
    public:
        Servo(uint8_t pin);
        void init();
        void setAngle(float angle);     // 0-180 degrees
        void disable();                 // cut PWM output (arms go limp)
        
    private:
        uint8_t _pin;
        uint32_t _slice;
        uint32_t angleToUs(float angle);
};

class BallMechanism {
    public:
        void init();
        void lower();
        void raise();
        void tilt();
        void disable();
    
    private:
        Servo _servo1;
        Servo _servo2;

    public:
        BallMechanism() : _servo1(SERVO_PWM_1_PIN), _servo2(SERVO_PWM_2_PIN) {}
};
