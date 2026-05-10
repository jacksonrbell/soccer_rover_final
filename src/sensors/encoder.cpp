#include "encoder.h"
#include "hardware/gpio.h"
#include "hardware/timer.h"
#include "pico/stdlib.h"

// static array to hold encoder instances for interrupt callbacks
static Encoder* _instances[2] = {nullptr, nullptr};

// interrupt callbacks (one per pin)
void gpio_callback(uint gpio, uint32_t events) {
    if (gpio == ENCODER_1_PIN && _instances[0]) _instances[0]->pulse();
    if (gpio == ENCODER_2_PIN && _instances[1]) _instances[1]->pulse();
}

Encoder::Encoder(uint8_t pin) {
    _pin =          pin;
    _count =        0;
    _lastPulseUs =  0;

    // register instance for interrupt callback
    if (pin == ENCODER_1_PIN) _instances[0] = this;
    if (pin == ENCODER_2_PIN) _instances[1] = this;
}

void Encoder::init() {
    gpio_init(_pin);
    gpio_set_dir(_pin, GPIO_IN);
    gpio_pull_up(_pin);
    _count = 0;

    // trigger on rising edge
    gpio_set_irq_enabled_with_callback(_pin, GPIO_IRQ_EDGE_RISE, true, gpio_callback);
}

void Encoder::pulse() {
    uint64_t now = time_us_64();
    if (now - _lastPulseUs < ENCODER_DEBOUNCE_US) return;
    _lastPulseUs = now;
    _count++;
}

int32_t Encoder::getCount() {
    return _count;
}

float Encoder::getDistance() {
    return _count * MM_PER_PULSE;
}

void Encoder::reset() {
    _count = 0;
    _lastPulseUs = 0;
}