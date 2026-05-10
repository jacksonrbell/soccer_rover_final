#pragma once
#include <stdint.h>

class PID {
    public:
        PID(float kp, float ki, float kd, float outMin, float outMax);
        float compute (float setPoint, float measured, float dt);
        void reset();
        void setGains(float kp, float ki, float kd);

    private:
        float _kp, _ki, _kd;
        float _outMin, _outMax;
        float _integral;
        float _prevError;
};
