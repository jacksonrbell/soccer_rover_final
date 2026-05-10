#pragma once

// i2c
#define I2C_BUS         i2c0
#define I2C_SDA_PIN     0
#define I2C_SCL_PIN     1
#define I2C_FREQ        100000

// sensor i2c addresses (shared addresses will be on separate i2c mux channels)
#define TCA9548A_ADDR   0x70
#define BNO055_ADDR     0x28
#define VL53L3CX_ADDR   0x29
#define INA219_ADDR     0x40

// tca9548a channels
#define TOF_LEFT_CHANNEL    0       // vl53l3cx
#define TOF_CENTER_CHANNEL  1
#define COLOR_CHANNEL       2       // tcs43725
#define TOF_RIGHT_CHANNEL   3
#define CP_RIGHT_CHANNEL    4       // ina219
#define IMU_CHANNEL         5       // bno055
#define CP_LEFT_CHANNEL     7       // ina219

// motor pins
#define MOTOR_PWM_A_PIN     6
#define MOTOR_IN_A1_PIN     8
#define MOTOR_IN_A2_PIN     7
#define MOTOR_PWM_B_PIN     11
#define MOTOR_IN_B1_PIN     9
#define MOTOR_IN_B2_PIN     10

// motor driver
#define MOTOR_STBY_PIN      22
#define MOTOR_STBY_DELAY_MS 20
#define MOTOR_1_TRIM        1.0f
#define MOTOR_2_TRIM        0.945f

// mode select pins
#define MODE_SELECT_PIN     17
#define POS_SELECTION_PIN   16

// servo pins
#define SERVO_PWM_1_PIN     13
#define SERVO_PWM_2_PIN     12

// line sensor pins
#define IR_OUT_1_PIN        26      // ADC0
#define IR_OUT_2_PIN        27      // ADC1
#define LINE_SENSOR_SEP_MM  152.0f  // physical separation between left and right sensors — measure on hardware

// wheel encoders
#define ENCODER_1_PIN       5
#define ENCODER_2_PIN       4
#define ENCODER_PPR         4                               // pulses per rev
#define ENCODER_DEBOUNCE_US 20000                           // 20ms min between pulses
#define WHEEL_DIA_MM        64.7f                         // wheel diameter
#define WHEEL_CIRC_MM       (3.14159f * WHEEL_DIA_MM)       // wheel circumference ~= 197
#define MM_PER_PULSE        (WHEEL_CIRC_MM / ENCODER_PPR)   // 49.5

// PID gains (tune on hardware)
#define HEADING_KP      0.008f
#define HEADING_KI      0.0f
#define HEADING_KD      0.006f

// navigation drive parameters
#define DRIVE_MIN_SPEED         0.40f
#define DRIVE_DEFAULT_SPEED     0.60f
#define SEARCH_SPEED            0.45f
#define DRIVE_APPROACH_SPEED    0.45f
#define DRIVE_SLOW_ZONE_MM      500.0f
#define DRIVE_ARRIVE_DIST_MM    63.0f
#define DRIVE_TIMEOUT_MS        15000
#define TOF_APPROACH_DIST_MM    55.0f
#define TOF_MAX_DETECT_MM       200.0f
#define TOF_MIN_SIGNAL_MCPS     0.0f         // minimum signal rate (MCPS) to accept a return; 0 = no filter; tune via tof_test
#define TOF_APPROACH_MISS_MAX   100          // high because Core 0 loop is 20ms but Core 1 only updates tofCenter every
                                             // ~43ms — each real sensor dropout looks like 2-3 misses (~2000ms real tolerance)

// ToF center ROI — 4x4 minimum enforced by hardware (Y axis inverted: TopLeftY > BotRightY)
// lower Y = physically higher aim; higher Y = toward floor

// 16x16 (full FOV — picks up floor on white surfaces)
//#define TOF_ROI_TOP_LEFT_X      0
//#define TOF_ROI_TOP_LEFT_Y      15
//#define TOF_ROI_BOT_RIGHT_X     15
//#define TOF_ROI_BOT_RIGHT_Y     0

// 8x8 centered
//define TOF_ROI_TOP_LEFT_X       4
//#define TOF_ROI_TOP_LEFT_Y      11
//#define TOF_ROI_BOT_RIGHT_X     11
//#define TOF_ROI_BOT_RIGHT_Y     4

// 8x8 shifted up 2
//#define TOF_ROI_TOP_LEFT_X      4
//#define TOF_ROI_TOP_LEFT_Y      9
//#define TOF_ROI_BOT_RIGHT_X     11
//#define TOF_ROI_BOT_RIGHT_Y     2

// 8x8 shifted up 4
#define TOF_ROI_TOP_LEFT_X      4
#define TOF_ROI_TOP_LEFT_Y      7
#define TOF_ROI_BOT_RIGHT_X     11
#define TOF_ROI_BOT_RIGHT_Y     0

// 4x4 center
//#define TOF_ROI_TOP_LEFT_X      6
//#define TOF_ROI_TOP_LEFT_Y      9
//#define TOF_ROI_BOT_RIGHT_X     9
//#define TOF_ROI_BOT_RIGHT_Y     6

// search scan parameters
#define TOF_SCAN_STEP_DEG       6.0f    // rotate this many degrees between stops (covers ball at up to 300mm)
#define TOF_SCAN_STOP_TOL_DEG   2.0f    // heading tolerance to consider step complete
#define TOF_SCAN_DWELL_MS       100    // ms between readings at each stop (one ToF cycle)
#define TOF_SCAN_READINGS       3       // readings taken per stop
#define TOF_SCAN_CONFIRM        1       // min valid readings required to declare detection
#define TOF_SCAN_LOCK_TIMEOUT   3       // max dwell cycles to wait for a valid reading before skipping step

// gameplay thresholds (tune on hardware)
#define BALL_DETECT_DISTANCE_MM     200
#define ROVER_DETECT_DISTANCE_MM    300
#define WAIT_TIMEOUT_MS             5000
#define AVOID_TURN_DEG              45.0f
#define LINE_DETECT_THRESH          2800
#define OVERCURRENT_THRESH_MA       1200.0f
#define OVERCURRENT_DURATION_MS     500

// ina219 registers
#define INA219_REG_CONFIG           0x00
#define INA219_REG_CURRENT          0x04
#define INA219_REG_CALIBRATION      0x05
#define INA219_CALIBRATION_VAL      0x1000
#define INA219_CURRENT_LSB_MA       1.0f

// bno055 registers
#define BNO055_OPR_MODE_REG         0x3D
#define BNO055_MODE_CONFIG          0x00
#define BNO055_MODE_IMUPLUS         0x08    // accel + gyro only (relative heading, no mag)
#define BNO055_CALIB_STAT_REG       0x35

#define BNO055_EUL_HEADING_LSB      0x1A

#define BNO055_ACC_OFFSET_X_LSB     0x55

// bno055 timing
#define BNO055_POWER_ON_DELAY       650
#define BNO055_MODE_CONFIG_DELAY    19
#define BNO055_MODE_SWITCH_DELAY    7

// tca34725 color detection thresholds
#define COLOR_RED_R_MIN             30.0f
#define COLOR_RED_G_MAX             20.0f
#define COLOR_RED_B_MAX             20.0f

#define COLOR_BLUE_B_MIN            60.0f
#define COLOR_BLUE_R_MAX            30.0f
#define COLOR_BLUE_G_MAX            30.0f

#define COLOR_GREEN_G_MIN           30.0f
#define COLOR_GREEN_R_MAX           20.0f
#define COLOR_GREEN_B_MAX           20.0f

// field dimensions
#define FIELD_WIDTH_MM              2134
#define FIELD_LENGTH_MM             3658
#define FIELD_CENTER_X_MM           1067
#define FIELD_CENTER_Y_MM           1829
#define GOAL_DEPTH_MM               305
#define GOAL_LEFT_X_MM              610
#define GOAL_RIGHT_X_MM             1524
#define OPP_GOAL_X_MM               1067.0f
#define OWN_GOAL_X_MM               1067.0f
#define OWN_GOAL_LINE_Y_MM          305.0f      // goal entrance (goals are 1' deep)
#define OPP_GOAL_LINE_Y_MM          3263.0f

// starting position (relative to IMU)
#define START_LEFT_X_MM             100
#define START_LEFT_Y_MM             170
#define START_RIGHT_X_MM            2034
#define START_RIGHT_Y_MM            170

// boundary correction thresholds
#define BOUNDARY_SNAP_THRESH_X      150.0f
#define BOUNDARY_SNAP_THRESH_Y      150.0f

// servo angles
#define SERVO_1_LOWER_ANGLE         0.0f
#define SERVO_1_RAISE_ANGLE         90.0f
#define SERVO_2_LOWER_ANGLE         180.0f
#define SERVO_2_RAISE_ANGLE         90.0f
#define SERVO_TILT_ANGLE            10.0f  // hold angle while driving to goal
#define SERVO_LOWER_STEP_DEG        2.0f   // degrees per step when lowering
#define SERVO_LOWER_STEP_MS         15     // ms between steps when lowering
