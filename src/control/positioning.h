#pragma once
#include <stdint.h>
#include "tuning.h"
#include "hardware/gpio.h"

enum class StartCorner {
    LEFT,
    RIGHT
};

struct Position {
    float x;
    float y;
    float heading;
};

class Positioning {
    public:
        void init();
        void update(float leftDistance, float rightDistance, float heading);
        void correctXPosition(float knownX);
        void correctYPosition(float knownY);
        void correctFromBoundary();
        Position getPosition();
        float headingToPoint(float targetX, float targetY);
        float distanceToPoint(float targetX, float targetY);
        StartCorner getCorner();
        bool isInOwnHalf();
        bool isInOpponentHalf();
        bool isInOwnGoal();
        bool isInOpponentGoal();
        void reset();
        void setReference();
        void setForwardHeading(float heading);

    private:
        Position _pos;
        StartCorner _corner;
        float _prevLeftDist;
        float _prevRightDist;
        float _referenceHeading;
        float _forwardHeading;
};