#pragma once
#include "hardware/i2c.h"
#include "tuning.h"

#ifdef __cplusplus

class TCA9548A {
    public:
        void init();
        bool selectChannel(uint8_t channel);
        void disableAll();
};

#endif

#ifdef __cplusplus
extern "C" {
#endif

void tca_select_channel(uint8_t channel);

#ifdef __cplusplus
}
#endif