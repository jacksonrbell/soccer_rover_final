#include "bno055.h"
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "sensors/tca9548a.h"
#include <cstring>
#include <cstdio>
#include "tuning.h"

void BNO055::init() {
    sleep_ms(BNO055_POWER_ON_DELAY);
    tca_select_channel(IMU_CHANNEL);

    // BNO055 powers on in CONFIG mode — write offsets before entering fusion mode,
    // then set IMUPLUS once. Avoids an illegal re-entry into the fusion mode
    // which resets the engine and discards the offsets.
    if (calibrationExists()) {
        loadCalibration();  // setConfigMode → write offsets → setIMUPlusMode
    } else {
        setIMUPlusMode();
    }
}

EulerAngles BNO055::getOrientation() {
    EulerAngles eul;
    tca_select_channel(IMU_CHANNEL);

    // tell sensor which register to start reading from
    uint8_t reg = BNO055_EUL_HEADING_LSB;
    i2c_write_blocking(I2C_BUS, BNO055_ADDR, &reg, 1, true);

    // read 6 bytes (increments through reg addresses)
    uint8_t buffer[6];
    i2c_read_blocking(I2C_BUS, BNO055_ADDR, buffer, 6, false);

    // combine lsb and msb into float (1/16 degree units)
    eul.heading = (int16_t)(buffer[1] << 8 | buffer[0]) / 16.0f;
    eul.roll = (int16_t)(buffer[3] << 8 | buffer[2]) / 16.0f;
    eul.pitch = (int16_t)(buffer[5] << 8 | buffer[4]) / 16.0f;

    return eul;
}

uint8_t BNO055::getCalibration() {
    tca_select_channel(IMU_CHANNEL);
    uint8_t reg = BNO055_CALIB_STAT_REG;
    i2c_write_blocking(I2C_BUS, BNO055_ADDR, &reg, 1, true);
    uint8_t status = 0;
    i2c_read_blocking(I2C_BUS, BNO055_ADDR, &status, 1, false);

    return status;
}

void BNO055::setConfigMode() {
    tca_select_channel(IMU_CHANNEL);
    uint8_t data[2] = {BNO055_OPR_MODE_REG, BNO055_MODE_CONFIG};
    i2c_write_blocking(I2C_BUS, BNO055_ADDR, data, 2, false);
    sleep_ms(BNO055_MODE_CONFIG_DELAY);
}

void BNO055::setIMUPlusMode() {
    tca_select_channel(IMU_CHANNEL);
    uint8_t data[2] = {BNO055_OPR_MODE_REG, BNO055_MODE_IMUPLUS};
    i2c_write_blocking(I2C_BUS, BNO055_ADDR, data, 2, false);
    sleep_ms(BNO055_MODE_SWITCH_DELAY);
}

bool BNO055::isCalibrated() {
    uint8_t status = getCalibration();
    uint8_t sys = (status >> 6) & 0x03;
    uint8_t gyr = (status >> 4) & 0x03;
    uint8_t acc = (status >> 2) & 0x03;

    return (sys == 3 && gyr == 3 && acc == 3);
}

void BNO055::saveCalibration() {
    // switch to config mode to read calibration regs
    setConfigMode();

    tca_select_channel(IMU_CHANNEL);
    uint8_t reg = BNO055_ACC_OFFSET_X_LSB;
    i2c_write_blocking(I2C_BUS, BNO055_ADDR, &reg, 1, true);

    uint8_t calibData[CALIB_DATA_SIZE];
    i2c_read_blocking(I2C_BUS, BNO055_ADDR, calibData, CALIB_DATA_SIZE, false);
    
    // build flash buffer with magic number and calib data
    uint8_t flashBuf[FLASH_PAGE_SIZE] = {0};
    flashBuf[0] = (CALIB_MAGIC >> 24) & 0xFF;
    flashBuf[1] = (CALIB_MAGIC >> 16) & 0xFF;
    flashBuf[2] = (CALIB_MAGIC >> 8) & 0xFF;
    flashBuf[3] =  CALIB_MAGIC & 0xFF;
    memcpy(&flashBuf[4], calibData, CALIB_DATA_SIZE);

    // write to flash (must disable interrupts)
    uint32_t interrupts = save_and_disable_interrupts();
    flash_range_erase(CALIB_FLASH_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(CALIB_FLASH_OFFSET, flashBuf, FLASH_PAGE_SIZE);
    restore_interrupts(interrupts);

    setIMUPlusMode();

    // debug
    printf("Calib data: ");
    for (int i = 0; i < CALIB_DATA_SIZE; i++) {
        printf("%02X ", calibData[i]);
    }
    printf("\n");
}

void BNO055::loadCalibration() {
    // read from flash
    const uint8_t* flashPtr = (const uint8_t*)(XIP_BASE + CALIB_FLASH_OFFSET);

    // switch to config mode to write to calib regs
    setConfigMode();

    tca_select_channel(IMU_CHANNEL);

    // write all 22 calib bytes 
    uint8_t buf[CALIB_DATA_SIZE + 1];
    buf[0] = BNO055_ACC_OFFSET_X_LSB;
    memcpy(&buf[1], &flashPtr[4], CALIB_DATA_SIZE);
    i2c_write_blocking(I2C_BUS, BNO055_ADDR, buf, CALIB_DATA_SIZE + 1, false);

    setIMUPlusMode();

    // debug
    printf("Loading calib: ");
    for (int i = 0; i < CALIB_DATA_SIZE; i++) {
        printf("%02X ", buf[i+1]);
    }
    printf("\n");
}

bool BNO055::calibrationExists() {
    const uint8_t* flashPtr = (const uint8_t*)(XIP_BASE + CALIB_FLASH_OFFSET);
    uint32_t magic = ((uint32_t)flashPtr[0] << 24) |
                     ((uint32_t)flashPtr[1] << 16) |
                     ((uint32_t)flashPtr[2] << 8) |
                      (uint32_t)flashPtr[3];

    return magic == CALIB_MAGIC;
}
