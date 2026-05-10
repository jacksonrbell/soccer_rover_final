#include "tca9548a.h"
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "tuning.h"

bool TCA9548A::selectChannel(uint8_t channel) {
    if (channel > 7 | channel == 6) return false;
    uint8_t data = 1 << channel;
    return i2c_write_blocking(I2C_BUS, TCA9548A_ADDR, &data, 1, false) == 1;
}

void TCA9548A::disableAll() {
    uint8_t data = 0x00;
    i2c_write_blocking(I2C_BUS, TCA9548A_ADDR, &data, 1, false);
}

void TCA9548A::init() {
    i2c_init(I2C_BUS, I2C_FREQ);
    gpio_set_function(I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA_PIN);
    gpio_set_function(I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SCL_PIN);
    disableAll();
}

extern "C" void tca_select_channel(uint8_t channel) {
    TCA9548A mux;
    mux.selectChannel(channel);
}