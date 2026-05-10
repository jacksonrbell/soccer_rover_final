#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "sensors/tca9548a.h"
#include "sensors/vl53l3cx.h"
#include "sensors/tcrt5000.h"
#include "sensors/tcs34725.h"
#include "sensors/encoder.h"
#include "sensors/ina219.h"
#include "imu/bno055.h"
#include "control/drive.h"
#include "control/pid.h"
#include "control/servo.h"
#include "control/positioning.h"
#include "tuning.h"
#include <cmath>
#include <cstdlib>

TCA9548A mux;
BNO055 imu;
VL53L3CX tofLeft(TOF_LEFT_CHANNEL);
VL53L3CX tofCenter(TOF_CENTER_CHANNEL);
VL53L3CX tofRight(TOF_RIGHT_CHANNEL);
TCRT5000 lineLeft(IR_OUT_1_PIN);
TCRT5000 lineRight(IR_OUT_2_PIN);
TCS34725 colorSensor;
Encoder encLeft(ENCODER_1_PIN);
Encoder encRight(ENCODER_2_PIN);
INA219 inaLeft(CP_LEFT_CHANNEL);
INA219 inaRight(CP_RIGHT_CHANNEL);
Drive drive;
BallMechanism mech;
Positioning positioning;

static bool g_isGoalie = false;

static float normalizeErr(float err) {
    if (err >  180.0f) err -= 360.0f;
    if (err < -180.0f) err += 360.0f;
    return err;
}

static void rotateTo(float targetHeading, bool clockwise) {
    while (true) {
        float h = imu.getOrientation().heading;
        float err = normalizeErr(targetHeading - h);
        if (fabsf(err) <= TOF_SCAN_STOP_TOL_DEG) { drive.stop(); return; }
        drive.setMotors(clockwise ?  SEARCH_SPEED : -SEARCH_SPEED,
                        clockwise ? -SEARCH_SPEED :  SEARCH_SPEED);
        sleep_ms(10);
    }
}

static bool isOvercurrent() {
    return inaLeft.getCurrent()  > OVERCURRENT_THRESH_MA ||
           inaRight.getCurrent() > OVERCURRENT_THRESH_MA;
}

static void updatePos() {
    positioning.update(encLeft.getDistance(), encRight.getDistance(),
                       imu.getOrientation().heading);
}

static void avoid() {
    sleep_ms(WAIT_TIMEOUT_MS);

    uint16_t dLeft  = tofLeft.getDistance();
    uint16_t dRight = tofRight.getDistance();
    bool leftBlocked  = dLeft  > 0 && dLeft  < ROVER_DETECT_DISTANCE_MM;
    bool rightBlocked = dRight > 0 && dRight < ROVER_DETECT_DISTANCE_MM;

    if (!leftBlocked && !rightBlocked) return;

    float h = imu.getOrientation().heading;
    float targetHeading;

    if (leftBlocked && !rightBlocked) {
        targetHeading = h + AVOID_TURN_DEG;
    } else if (rightBlocked && !leftBlocked) {
        targetHeading = h - AVOID_TURN_DEG;
    } else {
        Position pos = positioning.getPosition();
        targetHeading = pos.x < FIELD_CENTER_X_MM ? h + 90.0f : h - 90.0f;
    }

    if (targetHeading >= 360.0f) targetHeading -= 360.0f;
    if (targetHeading <    0.0f) targetHeading += 360.0f;

    rotateTo(targetHeading, normalizeErr(targetHeading - imu.getOrientation().heading) > 0.0f);
    updatePos();

    PID avoidPID(HEADING_KP, HEADING_KI, HEADING_KD, -0.2f, 0.2f);
    uint32_t lastMs = to_ms_since_boot(get_absolute_time());
    float startL = encLeft.getDistance();

    while (encLeft.getDistance() - startL < 300.0f) {
        if (lineLeft.onLine() || lineRight.onLine()) {
            drive.stop();
            updatePos();
            if (g_isGoalie && positioning.getPosition().y >= FIELD_CENTER_Y_MM - 200.0f)
                positioning.correctYPosition(FIELD_CENTER_Y_MM);
            else
                positioning.correctFromBoundary();
            return;
        }
        uint16_t dL = tofLeft.getDistance();
        uint16_t dR = tofRight.getDistance();
        if ((dL > 0 && dL < ROVER_DETECT_DISTANCE_MM) ||
            (dR > 0 && dR < ROVER_DETECT_DISTANCE_MM)) {
            drive.stop();
            updatePos();
            return;
        }
        uint32_t now = to_ms_since_boot(get_absolute_time());
        float dt = (now - lastMs) / 1000.0f;
        lastMs = now;
        if (dt <= 0.0f) dt = 0.001f;
        float headingErr = normalizeErr(targetHeading - imu.getOrientation().heading);
        float correction = avoidPID.compute(0.0f, headingErr, dt);
        drive.setMotors(DRIVE_MIN_SPEED - correction, DRIVE_MIN_SPEED + correction);
        updatePos();
        sleep_ms(20);
    }
    drive.stop();
    updatePos();
}

int main() {
    sleep_ms(5000);

    gpio_init(POS_SELECTION_PIN); gpio_set_dir(POS_SELECTION_PIN, GPIO_IN); gpio_pull_up(POS_SELECTION_PIN);
    gpio_init(MODE_SELECT_PIN);   gpio_set_dir(MODE_SELECT_PIN,   GPIO_IN); gpio_pull_up(MODE_SELECT_PIN);
    sleep_ms(5);

    bool isLeftSide      = (gpio_get(POS_SELECTION_PIN) == 0);
    bool isGoalie        = (gpio_get(MODE_SELECT_PIN)   == 0);
    bool searchClockwise = isLeftSide;

    g_isGoalie = isGoalie;
    float oppGoalY = isGoalie ? (float)FIELD_CENTER_Y_MM : OPP_GOAL_LINE_Y_MM;

    mux.init();
    imu.init();
    tofLeft.init();
    tofCenter.init();
    tofRight.init();
    lineLeft.init();
    lineRight.init();
    colorSensor.init();
    encLeft.init();
    encRight.init();
    drive.init();
    inaLeft.init();
    inaRight.init();
    positioning.init();

    if (positioning.getCorner() == StartCorner::LEFT != isLeftSide) {
        positioning.correctXPosition(isLeftSide ? START_LEFT_X_MM  : START_RIGHT_X_MM);
        positioning.correctYPosition(isLeftSide ? START_LEFT_Y_MM  : START_RIGHT_Y_MM);
    }

    mech.init();
    mech.raise();

    srand(to_ms_since_boot(get_absolute_time()));
    sleep_ms(3000);

    float forwardHeading = imu.getOrientation().heading;
    positioning.setForwardHeading(forwardHeading);

    {
        PID startPID(HEADING_KP, HEADING_KI, HEADING_KD, -0.2f, 0.2f);
        uint32_t lastMs = to_ms_since_boot(get_absolute_time());
        uint32_t overcurrentMs = 0;
        float    startL = encLeft.getDistance();

        while (encLeft.getDistance() - startL < 1500.0f) {
            uint32_t now = to_ms_since_boot(get_absolute_time());
            float dt = (now - lastMs) / 1000.0f;
            lastMs = now;
            if (dt <= 0.0f) dt = 0.001f;

            if (isOvercurrent()) {
                if (!overcurrentMs) overcurrentMs = now;
                if (now - overcurrentMs >= OVERCURRENT_DURATION_MS) { drive.stop(); break; }
            } else {
                overcurrentMs = 0;
            }

            float headingErr = normalizeErr(forwardHeading - imu.getOrientation().heading);
            float correction = startPID.compute(0.0f, headingErr, dt);
            drive.setMotors(DRIVE_DEFAULT_SPEED - correction, DRIVE_DEFAULT_SPEED + correction);
            updatePos();
            sleep_ms(20);
        }
        drive.stop();
        updatePos();
    }

    while (true) {

        bool     found           = false;
        uint16_t detectedDist    = 0;
        float    detectedHeading = 0.0f;

        float scanStart   = imu.getOrientation().heading;
        int   searchStep  = 0;
        const int searchSteps = (int)(180.0f / TOF_SCAN_STEP_DEG);

        while (searchStep < searchSteps) {
            searchStep++;
            float offset     = TOF_SCAN_STEP_DEG * searchStep * (searchClockwise ? 1.0f : -1.0f);
            float stepTarget = scanStart + offset;
            if (stepTarget >= 360.0f) stepTarget -= 360.0f;
            if (stepTarget <    0.0f) stepTarget += 360.0f;

            rotateTo(stepTarget, searchClockwise);
            updatePos();

            bool locked = false;
            for (int i = 0; i < TOF_SCAN_LOCK_TIMEOUT; i++) {
                sleep_ms(TOF_SCAN_DWELL_MS);
                if (tofCenter.getDistance() > 0) { locked = true; break; }
            }
            if (!locked) continue;

            int hits = 0;
            for (int i = 0; i < TOF_SCAN_READINGS; i++) {
                sleep_ms(TOF_SCAN_DWELL_MS);
                uint16_t d = tofCenter.getDistance();
                if (d > 0 && d < BALL_DETECT_DISTANCE_MM) {
                    hits++;
                    detectedDist = d;
                }
            }

            if (hits >= TOF_SCAN_CONFIRM) {
                uint16_t dLeft  = tofLeft.getDistance();
                uint16_t dRight = tofRight.getDistance();
                bool leftClear  = (dLeft  == 0 || dLeft  > detectedDist + 100);
                bool rightClear = (dRight == 0 || dRight > detectedDist + 100);
                if (!leftClear || !rightClear) continue;
                detectedHeading = imu.getOrientation().heading;
                found = true;
                break;
            }
        }

        if (!found) {
            sleep_ms(200);

            float fieldAngle    = positioning.headingToPoint(FIELD_CENTER_X_MM, FIELD_CENTER_Y_MM);
            float centerHeading = forwardHeading + fieldAngle;
            float offset        = (float)((rand() % 91) + (rand() % 91) - 90);
            float randomHeading = centerHeading + offset;
            if (randomHeading >= 360.0f) randomHeading -= 360.0f;
            if (randomHeading <    0.0f) randomHeading += 360.0f;

            rotateTo(randomHeading, normalizeErr(randomHeading - imu.getOrientation().heading) > 0.0f);
            updatePos();

            PID drivePID(HEADING_KP, HEADING_KI, HEADING_KD, -0.2f, 0.2f);
            uint32_t lastMs = to_ms_since_boot(get_absolute_time());
            uint32_t overcurrentMs = 0;
            float    startL = encLeft.getDistance();

            while (encLeft.getDistance() - startL < 305.0f) {
                if (lineLeft.onLine() || lineRight.onLine()) {
                    drive.stop();
                    updatePos();
                    if (g_isGoalie && positioning.getPosition().y >= FIELD_CENTER_Y_MM - 200.0f)
                        positioning.correctYPosition(FIELD_CENTER_Y_MM);
                    else
                        positioning.correctFromBoundary();
                    break;
                }

                uint16_t dLeft  = tofLeft.getDistance();
                uint16_t dRight = tofRight.getDistance();
                if ((dLeft  > 0 && dLeft  < ROVER_DETECT_DISTANCE_MM) ||
                    (dRight > 0 && dRight < ROVER_DETECT_DISTANCE_MM)) {
                    drive.stop();
                    updatePos();
                    break;
                }

                uint32_t now = to_ms_since_boot(get_absolute_time());
                float dt = (now - lastMs) / 1000.0f;
                lastMs = now;
                if (dt <= 0.0f) dt = 0.001f;

                if (isOvercurrent()) {
                    if (!overcurrentMs) overcurrentMs = now;
                    if (now - overcurrentMs >= OVERCURRENT_DURATION_MS) { drive.stop(); updatePos(); break; }
                } else {
                    overcurrentMs = 0;
                }

                float headingErr = normalizeErr(randomHeading - imu.getOrientation().heading);
                float correction = drivePID.compute(0.0f, headingErr, dt);
                drive.setMotors(DRIVE_DEFAULT_SPEED - correction, DRIVE_DEFAULT_SPEED + correction);
                updatePos();
                sleep_ms(20);
            }
            drive.stop();
            updatePos();
            continue;
        }

        float travelMm = (float)detectedDist - TOF_APPROACH_DIST_MM;

        {
            PID approachPID(HEADING_KP, HEADING_KI, HEADING_KD, -0.2f, 0.2f);
            uint32_t startMs    = to_ms_since_boot(get_absolute_time());
            uint32_t lastMs     = startMs;
            uint32_t overcurrentMs = 0;
            float    startL     = encLeft.getDistance();
            int      missCount  = 0;
            bool     approachOk = false;

            while (true) {
                uint32_t now = to_ms_since_boot(get_absolute_time());
                if (now - startMs > DRIVE_TIMEOUT_MS) { drive.stop(); break; }

                if (g_isGoalie && (lineLeft.onLine() || lineRight.onLine())) {
                    drive.stop();
                    updatePos();
                    positioning.correctYPosition(FIELD_CENTER_Y_MM);
                    break;
                }

                float    traveled = encLeft.getDistance() - startL;
                uint16_t liveDist = tofCenter.getDistance();

                if (liveDist > 0 && liveDist <= (uint16_t)TOF_MAX_DETECT_MM) {
                    missCount = 0;
                    if (liveDist <= (uint16_t)TOF_APPROACH_DIST_MM) {
                        drive.stop(); approachOk = true; break;
                    }
                } else {
                    if (++missCount > TOF_APPROACH_MISS_MAX) { drive.stop(); break; }
                }

                if (traveled >= travelMm) {
                    drive.stop(); approachOk = true; break;
                }

                if (isOvercurrent()) {
                    if (!overcurrentMs) overcurrentMs = now;
                    if (now - overcurrentMs >= OVERCURRENT_DURATION_MS) {
                        drive.stop(); approachOk = true; break;
                    }
                } else {
                    overcurrentMs = 0;
                }

                float dt = (now - lastMs) / 1000.0f;
                lastMs = now;
                if (dt <= 0.0f) dt = 0.001f;

                float headingErr = normalizeErr(detectedHeading - imu.getOrientation().heading);
                float correction = approachPID.compute(0.0f, headingErr, dt);
                drive.setMotors(DRIVE_APPROACH_SPEED - correction, DRIVE_APPROACH_SPEED + correction);
                updatePos();
                sleep_ms(20);
            }

            updatePos();
            if (!approachOk) continue;
        }

        mech.lower();
        sleep_ms(500);
        mech.disable();

        TCS34725::DetectedColor detected = colorSensor.detectColor();

        float goalX, goalY;
        if (detected == TCS34725::DetectedColor::BLUE ||
            detected == TCS34725::DetectedColor::GREEN) {
            goalX = OWN_GOAL_X_MM;
            goalY = OWN_GOAL_LINE_Y_MM;
        } else if (detected == TCS34725::DetectedColor::RED ||
                   detected == TCS34725::DetectedColor::WHITE) {
            goalX = OPP_GOAL_X_MM;
            goalY = oppGoalY;
        } else {
            mech.raise();
            sleep_ms(500);
            continue;
        }

        mech.tilt();
        updatePos();

        {
            Position cur = positioning.getPosition();
            bool toLeftWall = cur.x < (float)FIELD_WIDTH_MM / 2.0f;

            float wallHeading = toLeftWall ? forwardHeading - 90.0f : forwardHeading + 90.0f;
            if (wallHeading >= 360.0f) wallHeading -= 360.0f;
            if (wallHeading <    0.0f) wallHeading += 360.0f;

            rotateTo(wallHeading, normalizeErr(wallHeading - imu.getOrientation().heading) > 0.0f);
            updatePos();

            PID wallPID(HEADING_KP, HEADING_KI, HEADING_KD, -0.2f, 0.2f);
            uint32_t startMs = to_ms_since_boot(get_absolute_time());
            uint32_t lastMs  = startMs;
            uint32_t overcurrentMs = 0;
            bool  lineFstTriggered = false;
            bool  lineFstLeft      = false;
            float lineImuAtFst     = 0.0f;
            float lineEncAtFst     = 0.0f;

            while (true) {
                uint32_t now = to_ms_since_boot(get_absolute_time());
                if (now - startMs > DRIVE_TIMEOUT_MS) { drive.stop(); break; }

                bool lOn = lineLeft.onLine(), rOn = lineRight.onLine();
                if (lOn || rOn) {
                    if (!lineFstTriggered) {
                        if (lOn && rOn) {
                            drive.stop();
                            updatePos();
                            positioning.correctFromBoundary();
                            break;
                        }
                        lineFstTriggered = true;
                        lineFstLeft      = lOn;
                        lineImuAtFst     = imu.getOrientation().heading;
                        lineEncAtFst     = encLeft.getDistance();
                    } else {
                        bool secondFired = lineFstLeft ? rOn : lOn;
                        bool timedOut    = encLeft.getDistance() - lineEncAtFst > LINE_SENSOR_SEP_MM * 2.0f;
                        if (secondFired || timedOut) {
                            drive.stop();
                            updatePos();
                            if (secondFired) {
                                float encDelta = encLeft.getDistance() - lineEncAtFst;
                                float alpha    = atan2f(encDelta, LINE_SENSOR_SEP_MM) * (180.0f / 3.14159f);
                                float sAlpha   = lineFstLeft ? alpha : -alpha;
                                if (fabsf(sAlpha) <= 30.0f) {
                                    float perpHeading = lineImuAtFst - sAlpha;
                                    float newFwd = toLeftWall ? perpHeading + 90.0f : perpHeading - 90.0f;
                                    if (newFwd >= 360.0f) newFwd -= 360.0f;
                                    if (newFwd <    0.0f) newFwd += 360.0f;
                                    forwardHeading = newFwd;
                                    positioning.setForwardHeading(forwardHeading);
                                }
                            }
                            positioning.correctFromBoundary();
                            break;
                        }
                    }
                }

                uint16_t dLeft  = tofLeft.getDistance();
                uint16_t dRight = tofRight.getDistance();
                if ((dLeft  > 0 && dLeft  < ROVER_DETECT_DISTANCE_MM) ||
                    (dRight > 0 && dRight < ROVER_DETECT_DISTANCE_MM)) {
                    drive.stop();
                    avoid();
                    rotateTo(wallHeading, normalizeErr(wallHeading - imu.getOrientation().heading) > 0.0f);
                    updatePos();
                    lastMs = to_ms_since_boot(get_absolute_time());
                    lineFstTriggered = false;
                    continue;
                }

                if (isOvercurrent()) {
                    if (!overcurrentMs) overcurrentMs = now;
                    if (now - overcurrentMs >= OVERCURRENT_DURATION_MS) { drive.stop(); updatePos(); break; }
                } else {
                    overcurrentMs = 0;
                }

                float dt = (now - lastMs) / 1000.0f;
                lastMs = now;
                if (dt <= 0.0f) dt = 0.001f;
                float headingErr = normalizeErr(wallHeading - imu.getOrientation().heading);
                float correction = wallPID.compute(0.0f, headingErr, dt);
                drive.setMotors(DRIVE_DEFAULT_SPEED - correction, DRIVE_DEFAULT_SPEED + correction);
                updatePos();
                sleep_ms(20);
            }

            {
                PID backPID(HEADING_KP, HEADING_KI, HEADING_KD, -0.2f, 0.2f);
                uint32_t lastMs = to_ms_since_boot(get_absolute_time());
                uint32_t overcurrentMs = 0;
                float startL = encLeft.getDistance();
                while (encLeft.getDistance() - startL < 200.0f) {
                    uint32_t now = to_ms_since_boot(get_absolute_time());
                    float dt = (now - lastMs) / 1000.0f;
                    lastMs = now;
                    if (dt <= 0.0f) dt = 0.001f;
                    if (isOvercurrent()) {
                        if (!overcurrentMs) overcurrentMs = now;
                        if (now - overcurrentMs >= OVERCURRENT_DURATION_MS) { drive.stop(); break; }
                    } else {
                        overcurrentMs = 0;
                    }
                    float headingErr = normalizeErr(wallHeading - imu.getOrientation().heading);
                    float correction = backPID.compute(0.0f, headingErr, dt);
                    drive.setMotors(-DRIVE_DEFAULT_SPEED - correction, -DRIVE_DEFAULT_SPEED + correction);
                    updatePos();
                    sleep_ms(20);
                }
                drive.stop();
                updatePos();
            }

            float fieldHeading = wallHeading + 180.0f;
            if (fieldHeading >= 360.0f) fieldHeading -= 360.0f;
            rotateTo(fieldHeading, normalizeErr(fieldHeading - imu.getOrientation().heading) > 0.0f);
            updatePos();
        }

        float fieldAngle = positioning.headingToPoint(goalX, goalY);
        float refHeading = forwardHeading + fieldAngle;
        if (refHeading >= 360.0f) refHeading -= 360.0f;
        if (refHeading <    0.0f) refHeading += 360.0f;

        rotateTo(refHeading, normalizeErr(refHeading - imu.getOrientation().heading) > 0.0f);
        updatePos();

        bool scored = false;
        uint32_t scoreStartMs = to_ms_since_boot(get_absolute_time());

        while (!scored) {
            PID scorePID(HEADING_KP, HEADING_KI, HEADING_KD, -0.2f, 0.2f);
            uint32_t lastMs    = to_ms_since_boot(get_absolute_time());
            uint32_t overcurrentMs = 0;
            bool     needAvoid = false;

            while (true) {
                uint32_t now = to_ms_since_boot(get_absolute_time());
                if (now - scoreStartMs > DRIVE_TIMEOUT_MS) { drive.stop(); scored = true; break; }

                if (!g_isGoalie) {
                    if (lineLeft.onLine() || lineRight.onLine()) {
                        drive.stop();
                        updatePos();
                        positioning.correctYPosition(goalY);
                        scored = true;
                        break;
                    }
                } else if (goalY >= (float)FIELD_CENTER_Y_MM) {
                    Position pos = positioning.getPosition();
                    if (fabsf(pos.y - goalY) <= DRIVE_ARRIVE_DIST_MM) {
                        drive.stop();
                        scored = true;
                        break;
                    }
                } else {
                    if (lineLeft.onLine() || lineRight.onLine()) {
                        updatePos();
                        if (fabsf(positioning.getPosition().y - goalY) <= DRIVE_SLOW_ZONE_MM) {
                            drive.stop();
                            positioning.correctYPosition(goalY);
                            scored = true;
                            break;
                        }
                    }
                }

                uint16_t dLeft  = tofLeft.getDistance();
                uint16_t dRight = tofRight.getDistance();
                if ((dLeft  > 0 && dLeft  < ROVER_DETECT_DISTANCE_MM) ||
                    (dRight > 0 && dRight < ROVER_DETECT_DISTANCE_MM)) {
                    drive.stop();
                    avoid();
                    needAvoid = true;
                    break;
                }

                if (isOvercurrent()) {
                    if (!overcurrentMs) overcurrentMs = now;
                    if (now - overcurrentMs >= OVERCURRENT_DURATION_MS) {
                        drive.stop(); scored = true; break;
                    }
                } else {
                    overcurrentMs = 0;
                }

                float dt = (now - lastMs) / 1000.0f;
                lastMs = now;
                if (dt <= 0.0f) dt = 0.001f;

                float headingErr = normalizeErr(refHeading - imu.getOrientation().heading);
                float correction = scorePID.compute(0.0f, headingErr, dt);
                drive.setMotors(DRIVE_DEFAULT_SPEED - correction, DRIVE_DEFAULT_SPEED + correction);
                updatePos();
                sleep_ms(20);
            }

            updatePos();
            if (needAvoid) {
                float newAngle = positioning.headingToPoint(goalX, goalY);
                refHeading = forwardHeading + newAngle;
                if (refHeading >= 360.0f) refHeading -= 360.0f;
                if (refHeading <    0.0f) refHeading += 360.0f;
                rotateTo(refHeading, normalizeErr(refHeading - imu.getOrientation().heading) > 0.0f);
                updatePos();
            }
        }

        mech.raise();
        sleep_ms(500);
    }
}
