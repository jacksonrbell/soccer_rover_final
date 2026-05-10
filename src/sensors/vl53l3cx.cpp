#include "vl53l3cx.h"
#include "vl53lx_api.h"
#include "tca9548a.h"
#include "vl53lx_platform.h"
#include "pico/stdlib.h"
#include "tuning.h"

VL53L3CX::VL53L3CX(uint8_t channel) {
    _channel = channel;
}

void VL53L3CX::init() {
    _dev.i2c_slave_address = VL53L3CX_ADDR;
    _dev.tca_channel = _channel;
    tca_select_channel(_channel);

    VL53LX_Error status;
    
    status = VL53LX_DataInit(&_dev);
    printf("DataInit status: %d\n", status);

    // narrow to centered 4x4 SPAD ROI (~6 deg FoV vs 25 deg full array)
    VL53LX_UserRoi_t roi;
    roi.TopLeftX  = TOF_ROI_TOP_LEFT_X;
    roi.TopLeftY  = TOF_ROI_TOP_LEFT_Y;
    roi.BotRightX = TOF_ROI_BOT_RIGHT_X;
    roi.BotRightY = TOF_ROI_BOT_RIGHT_Y;
    status = VL53LX_SetUserROI(&_dev, &roi);
    printf("SetUserROI status: %d\n", status);

    status = VL53LX_SetMeasurementTimingBudgetMicroSeconds(&_dev, 33000);
    printf("TimingBudget status: %d\n", status);

    status = VL53LX_StartMeasurement(&_dev);
    printf("StartMeasurement status: %d\n", status);
} 

bool VL53L3CX::isDataReady() {
    tca_select_channel(_channel);
    uint8_t ready = 0;
    VL53LX_GetMeasurementDataReady(&_dev, &ready);
    return ready != 0;
}

uint16_t VL53L3CX::getDistance() {
    tca_select_channel(_channel);

    uint8_t dataReady = 0;
    VL53LX_GetMeasurementDataReady(&_dev, &dataReady);
    for (uint32_t timeout = 0; dataReady == 0 && timeout < 500; timeout++) {
        sleep_ms(1);
        VL53LX_GetMeasurementDataReady(&_dev, &dataReady);
    }

    if (dataReady == 0) {
        return 0;  // timed out
    }

    VL53LX_MultiRangingData_t rangingData;
    VL53LX_GetMultiRangingData(&_dev, &rangingData);

    // take the nearest valid object — ball is always closer than background
    uint16_t distance = 0;
    for (int i = 0; i < rangingData.NumberOfObjectsFound; i++) {
        VL53LX_TargetRangeData_t& r = rangingData.RangeData[i];
        if (r.RangeStatus != VL53LX_RANGESTATUS_RANGE_VALID &&
            r.RangeStatus != VL53LX_RANGESTATUS_RANGE_VALID_MIN_RANGE_CLIPPED &&
            r.RangeStatus != VL53LX_RANGESTATUS_RANGE_VALID_NO_WRAP_CHECK_FAIL &&
            r.RangeStatus != VL53LX_RANGESTATUS_RANGE_VALID_MERGED_PULSE) continue;
        if (TOF_MIN_SIGNAL_MCPS > 0.0f &&
            r.SignalRateRtnMegaCps < (uint32_t)(TOF_MIN_SIGNAL_MCPS * 65536.0f)) continue;
        uint16_t d = (uint16_t)r.RangeMilliMeter;
        if (distance == 0 || d < distance) distance = d;
    }

    VL53LX_ClearInterruptAndStartMeasurement(&_dev);
    return distance;
}