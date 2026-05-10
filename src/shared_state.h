#pragma once
#include "pico/stdlib.h"
#include "pico/mutex.h"
#include <stdint.h>

struct SharedState {
    // imu
    float heading;
    float pitch;
    float roll;

    // tof distances (mm)
    uint16_t tofLeft;
    uint16_t tofCenter;
    uint16_t tofRight;

    // line sensors
    bool lineLeft;
    bool lineRight;

    // current monitoring
    float currentRight;
    float currentLeft;

    // color sensor
    float colorR;
    float colorG;
    float colorB;

    // encoder distances
    float encoderLeft;
    float encoderRight;

    // mutex
    mutex_t lock;
};

// global instance accessible from both cores
extern SharedState g_state;