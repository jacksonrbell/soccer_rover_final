#include "servo.h"
#include "hardware/pwm.h"
#include "hardware/gpio.h"
#include "pico/stdlib.h"
#include "tuning.h"

// MG995 servo pulse range: 500-2500us at 50Hz
#define SERVO_MIN_US    500
#define SERVO_MAX_US    2500
#define SERVO_FREQ_HZ   50
#define SERVO_WRAP      24999

Servo::Servo(uint8_t pin) {
    _pin = pin;
}

void Servo::init() {
    gpio_set_function(_pin, GPIO_FUNC_PWM);
    _slice = pwm_gpio_to_slice_num(_pin);

    pwm_config config = pwm_get_default_config();
    pwm_config_set_clkdiv(&config, 100.0f);
    pwm_config_set_wrap(&config, SERVO_WRAP);
    pwm_init(_slice, &config, true);
}

uint32_t Servo::angleToUs(float angle) {
    if (angle < 0.0f)   angle = 0.0f;
    if (angle > 180.0f) angle = 180.0f;

    return (uint32_t)(SERVO_MIN_US + (angle / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US));
}

void Servo::setAngle(float angle) {
    uint32_t us = angleToUs(angle);
    uint32_t level = (uint32_t)(us * 1.25f);
    pwm_set_gpio_level(_pin, level);
}

void Servo::disable() {
    pwm_set_gpio_level(_pin, 0);
}

void BallMechanism::init() {
    _servo1.init();
    _servo2.init();
    raise();
}

void BallMechanism::lower() {
    float s1 = SERVO_1_RAISE_ANGLE;
    float s2 = SERVO_2_RAISE_ANGLE;
    while (s1 > SERVO_1_LOWER_ANGLE || s2 < SERVO_2_LOWER_ANGLE) {
        s1 -= SERVO_LOWER_STEP_DEG;
        s2 += SERVO_LOWER_STEP_DEG;
        if (s1 < SERVO_1_LOWER_ANGLE) s1 = SERVO_1_LOWER_ANGLE;
        if (s2 > SERVO_2_LOWER_ANGLE) s2 = SERVO_2_LOWER_ANGLE;
        _servo1.setAngle(s1);
        _servo2.setAngle(s2);
        sleep_ms(SERVO_LOWER_STEP_MS);
    }
}

void BallMechanism::raise() {
    _servo1.setAngle(SERVO_1_RAISE_ANGLE);
    _servo2.setAngle(SERVO_2_RAISE_ANGLE);
}

void BallMechanism::tilt() {
    _servo1.setAngle(SERVO_1_LOWER_ANGLE + SERVO_TILT_ANGLE);
    _servo2.setAngle(SERVO_2_LOWER_ANGLE - SERVO_TILT_ANGLE);
}

void BallMechanism::disable() {
    _servo1.disable();
    _servo2.disable();
}
