#include "drive.h"
#include "hardware/pwm.h"
#include "hardware/gpio.h"
#include "pico/stdlib.h"
#include "tuning.h"
#include <cmath>

void Drive::init() {
    // direction pins
    gpio_init(MOTOR_IN_A1_PIN);
    gpio_init(MOTOR_IN_A2_PIN);
    gpio_init(MOTOR_IN_B1_PIN);
    gpio_init(MOTOR_IN_B2_PIN);
    gpio_set_dir(MOTOR_IN_A1_PIN, GPIO_OUT);
    gpio_set_dir(MOTOR_IN_A2_PIN, GPIO_OUT);
    gpio_set_dir(MOTOR_IN_B1_PIN, GPIO_OUT);
    gpio_set_dir(MOTOR_IN_B2_PIN, GPIO_OUT);

    // pwm pins
    gpio_set_function(MOTOR_PWM_A_PIN, GPIO_FUNC_PWM);
    gpio_set_function(MOTOR_PWM_B_PIN, GPIO_FUNC_PWM);

    uint sliceA = pwm_gpio_to_slice_num(MOTOR_PWM_A_PIN);
    uint sliceB = pwm_gpio_to_slice_num(MOTOR_PWM_B_PIN);
    pwm_set_wrap(sliceA, 255);
    pwm_set_wrap(sliceB, 255);
    pwm_set_enabled(sliceA, true);
    pwm_set_enabled(sliceB, true);

    // enable motor driver
    gpio_init(MOTOR_STBY_PIN);
    gpio_set_dir(MOTOR_STBY_PIN, GPIO_OUT);
    sleep_ms(MOTOR_STBY_DELAY_MS);
    gpio_put(MOTOR_STBY_PIN, 1);
}

void Drive::setMotorA(float speed) {
    bool fwd = speed >= 0;
    uint8_t pwm = (uint8_t)(fabs(speed) * 255.0f);

    // motor A direction
    gpio_put(MOTOR_IN_A1_PIN, fwd ? 0 : 1);
    gpio_put(MOTOR_IN_A2_PIN, fwd ? 1 : 0);
    pwm_set_gpio_level(MOTOR_PWM_A_PIN, pwm);
}

void Drive::setMotorB(float speed) {
    bool fwd = speed >= 0;
    uint8_t pwm = (uint8_t)(fabs(speed) * 255.0f);

    // motor B direction (opposite motor A)
    gpio_put(MOTOR_IN_B1_PIN, fwd ? 1 : 0);
    gpio_put(MOTOR_IN_B2_PIN, fwd ? 0 : 1);
    pwm_set_gpio_level(MOTOR_PWM_B_PIN, pwm);
}

void Drive::setMotors(float left, float right) {
    left  = left  * MOTOR_1_TRIM;
    right = right * MOTOR_2_TRIM;
    // clamp to -1.0 to 1.0
    if (left  >  1.0f) left  =  1.0f;
    if (left  < -1.0f) left  = -1.0f;
    if (right >  1.0f) right =  1.0f;
    if (right < -1.0f) right = -1.0f;

    setMotorA(left);
    setMotorB(right);
}

void Drive::stop() {
    setMotors(0.0f, 0.0f);
}
