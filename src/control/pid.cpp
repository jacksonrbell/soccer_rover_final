#include "pid.h"

PID::PID(float kp, float ki, float kd, float outMin, float outMax) {
    _kp =           kp;
    _ki =           ki;
    _kd =           kd;
    _outMin =       outMin;
    _outMax =       outMax;
    _integral =     0.0f;
    _prevError =    0.0f;
}

float PID::compute(float setPoint, float measured, float dt) {
    float error = setPoint - measured;

    // anti-windup, only integrate if output isn't saturated
    _integral += error * dt;

    // clamp integral to output range
    if (_integral > _outMax) _integral = _outMax;
    if (_integral < _outMin) _integral = _outMin;

    float derivative = (error - _prevError) / dt;
    _prevError = error;

    float output = _kp * error + _ki * _integral + _kd * derivative;

    // clamp output
    if (output > _outMax) output = _outMax;
    if (output < _outMin) output = _outMin;

    return output;
}

void PID::reset() {
    _integral = 0.0f;
    _prevError = 0.0f;
}

void PID::setGains(float kp, float ki, float kd) {
    _kp = kp;
    _ki = ki;
    _kd = kd;
}