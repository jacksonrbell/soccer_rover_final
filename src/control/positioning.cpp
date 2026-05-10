#include "positioning.h"
#include "hardware/gpio.h"
#include "pico/stdlib.h"
#include "shared_state.h"
#include "tuning.h"
#include <cmath>

void Positioning::init() {
    // read start corner from switch
    gpio_init(POS_SELECTION_PIN);
    gpio_set_dir(POS_SELECTION_PIN, GPIO_IN);
    gpio_pull_up(POS_SELECTION_PIN);

    _corner = gpio_get(POS_SELECTION_PIN) ? StartCorner::RIGHT : StartCorner::LEFT;

    // set starting position based on corner
    if (_corner == StartCorner::LEFT) {
        _pos.x = START_LEFT_X_MM;
        _pos.y = START_LEFT_Y_MM;
    } else {
        _pos.x = START_RIGHT_X_MM;
        _pos.y = START_RIGHT_Y_MM;
    }

    _pos.heading = 0.0f;
    _prevLeftDist = 0.0f;
    _prevRightDist = 0.0f;
    _forwardHeading = 0.0f;
}

void Positioning::update(float leftDistance, float rightDistance, float heading) {
    // dist traveled since last update
    float deltaLeft = leftDistance - _prevLeftDist;
    float deltaRight = rightDistance - _prevRightDist;

    _prevLeftDist = leftDistance;
    _prevRightDist = rightDistance;

    // avg distance traveled
    float deltaDist = (deltaLeft + deltaRight) / 2.0f;

    // heading relative to field +Y (straight toward opponent goal)
    float relHeading = heading - _forwardHeading;
    float headingRad = relHeading * (3.14159f / 180.0f);

    _pos.x += deltaDist * sinf(headingRad);
    _pos.y += deltaDist * cosf(headingRad);
    _pos.heading = heading;
}

void Positioning::correctXPosition(float knownX) {
    _pos.x = knownX;
}

void Positioning::correctYPosition(float knownY) {
    _pos.y = knownY;
}

void Positioning::correctFromBoundary() {
    // x axis corrections
    if (_pos.x < BOUNDARY_SNAP_THRESH_X) {
        _pos.x = 0.0f;
    } else if (_pos.x > FIELD_WIDTH_MM - BOUNDARY_SNAP_THRESH_X) {
        _pos.x = FIELD_WIDTH_MM;
    }

    // y axis corrections
    if (_pos.y < BOUNDARY_SNAP_THRESH_Y) {
        _pos.y = 0.0f;
    } else if (_pos.y > FIELD_LENGTH_MM - BOUNDARY_SNAP_THRESH_Y) {
        _pos.y = FIELD_LENGTH_MM;
    }
}

Position Positioning::getPosition() {
    return _pos;
}

float Positioning::headingToPoint(float targetX, float targetY) {
    float dx = targetX - _pos.x;
    float dy = targetY - _pos.y;
    float angle = atan2f(dx, dy) * (180.0f / 3.14159f);
    if (angle < 0) angle += 360.0f;

    return angle;
}

float Positioning::distanceToPoint(float targetX, float targetY) {
    float dx = targetX - _pos.x;
    float dy = targetY - _pos.y;

    return sqrtf(dx * dx + dy * dy);
}

StartCorner Positioning::getCorner() {
    return _corner;
}

bool Positioning::isInOwnHalf() {
    return _pos.y <= FIELD_CENTER_Y_MM;
}

bool Positioning::isInOpponentHalf() {
    return _pos.y > FIELD_CENTER_Y_MM;
}

bool Positioning::isInOwnGoal() {
    return (_pos.y <= GOAL_DEPTH_MM) &&
           (_pos.x >= GOAL_LEFT_X_MM) &&
           (_pos.x <= GOAL_RIGHT_X_MM);
}

bool Positioning::isInOpponentGoal() {
    return (_pos.y >= (FIELD_LENGTH_MM - GOAL_DEPTH_MM)) &&
           (_pos.x >= GOAL_LEFT_X_MM) &&
           (_pos.x <= GOAL_RIGHT_X_MM);
}

void Positioning::reset() {
    _prevLeftDist = 0.0f;
    _prevRightDist = 0.0f;
    init();
}

void Positioning::setReference() {
    _referenceHeading = g_state.heading;
}

void Positioning::setForwardHeading(float heading) {
    _forwardHeading = heading;
}
