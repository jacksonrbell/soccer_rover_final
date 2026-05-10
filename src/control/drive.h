#pragma once
#include <stdint.h>
#include "tuning.h"

class Drive {
    public:
        void init();
        void setMotors(float left, float right);    // -1.0 to 1.0
        void stop();
    private:
        void setMotorA(float speed);                // same range as above
        void setMotorB(float speed);
};