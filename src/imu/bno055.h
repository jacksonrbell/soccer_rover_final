#pragma once
#include "hardware/i2c.h"
#include "hardware/flash.h"
#include "hardware/sync.h"
#include "tuning.h"

#define CALIB_FLASH_OFFSET  (256 * 1024)    // store at 256KB in flash
#define CALIB_MAGIC         0xCAFEBABE      // number to verify valid data
#define CALIB_DATA_SIZE     22              // number of calibration bytes

struct EulerAngles {
    float heading;
    float roll;
    float pitch;
};

class BNO055 {
    public:
        void init();
        EulerAngles getOrientation();
        uint8_t getCalibration();
        bool isCalibrated();
        void saveCalibration();
        void loadCalibration();
        bool calibrationExists();
    private:
        void setConfigMode();
        void setIMUPlusMode();
};
