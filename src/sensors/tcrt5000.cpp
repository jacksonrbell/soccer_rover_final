#include "tcrt5000.h"
#include "hardware/adc.h"
#include "tuning.h"

TCRT5000::TCRT5000(uint8_t pin) {
    _pin = pin;
    _adcChannel = pin - 26u;
}

void TCRT5000::init() {
    adc_init();
    adc_gpio_init(_pin);
}

int TCRT5000::read() {
    adc_select_input(_adcChannel);
    return (int)adc_read();
}

bool TCRT5000::onLine() {
    return read() > LINE_DETECT_THRESH;
}