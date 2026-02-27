#include "config.hpp"
#include "barc/allianceColor.hpp"
#include "barc/log.hpp"
#include "barc/odom.hpp"
#include "barc/pid.hpp"
#include "barc/trackingWheel.hpp"
#include "main.h"
#include "pros/distance.hpp"
#include "pros/optical.hpp"
#include <cmath>

// default alliance color (can be changed on brain)
AllianceColor color = barc::RED;

// side of field to run auton (can be changed on brain)
AutonSide side = barc::RIGHT;

// auton program to run by default (can be changed on brain)
AutonType autonType = barc::FOUR_WING;

pros::Controller controller(pros::E_CONTROLLER_MASTER);

// left side of drivetrain motors (negative means reversed)

#define LEFT_MOTOR_PORT_F -13
#define LEFT_MOTOR_PORT_M -12
#define LEFT_MOTOR_PORT_B -11
#define LEFT_MOTOR_PORT_5W 14

pros::MotorGroup leftMotors{{LEFT_MOTOR_PORT_F, LEFT_MOTOR_PORT_M, LEFT_MOTOR_PORT_B, LEFT_MOTOR_PORT_5W},
                            pros::MotorGears::blue,
                            pros::MotorUnits::degrees};

// right side of drivetrain motors

#define RIGHT_MOTOR_PORT_F 20
#define RIGHT_MOTOR_PORT_M 19
#define RIGHT_MOTOR_PORT_B 18
#define RIGHT_MOTOR_PORT_5W -17

pros::MotorGroup rightMotors{{RIGHT_MOTOR_PORT_F, RIGHT_MOTOR_PORT_M, RIGHT_MOTOR_PORT_B, RIGHT_MOTOR_PORT_5W},
                             pros::MotorGears::blue,
                             pros::MotorUnits::degrees};

// vertical odometry wheel port, diameter, and distance

#define VERTICAL_PORT -15
#define VERTICAL_WHEEL_DIAMETER 2
#define VERTICAL_DISTANCE -0.5

pros::Rotation vertical{VERTICAL_PORT};
TrackingWheel verticalWheel{&vertical, VERTICAL_WHEEL_DIAMETER, VERTICAL_DISTANCE};

// horizontal odometry wheel port, diameter, and distance

#define HORIZONTAL_PORT -16
#define HORIZONTAL_WHEEL_DIAMETER 2
#define HORIZONTAL_DISTANCE -2

pros::Rotation horizontal{HORIZONTAL_PORT};
TrackingWheel horizontalWheel{&horizontal, HORIZONTAL_WHEEL_DIAMETER, HORIZONTAL_DISTANCE};

// inertial sensor (IMU_SCALE is how much the imu reports when the robot spins 360 deg)

#define IMU_PORT 3
// #define IMU_SCALE 359.802 // v1
// #define IMU_SCALE 360.398 // v2
// #define IMU_SCALE 360.29288 // v3
#define IMU_SCALE 359.4386 // v4
// #define IMU_SCALE 360.0   // testing

Inertial imu{IMU_PORT, IMU_SCALE};

Odometry twoWheelOdometry{&verticalWheel, &horizontalWheel, imu, barc::OdometryType::VERTICAL_HORIZONTAL};

// lateralPID = forward/backward movement
// curvePID = curve movement in move to point & move to pose
// angularPID = turning movement
// swingPID = swing movement

// PID constants
DynamicPID lateralPID{{9, 0, 50}};
/*
|  P    | I | D   | Slew | Drift After Stopping | Time for 24in |
|-------|---|-----|------|----------------------|---------------|
|  9.0  | 0 | 50  | 7    | 1.3 in               | 700 ms        |
|  8.5  | 0 | 50  | 7    | 1.0 in               | 720 ms        |
|  8.0  | 0 | 50  | 7    | 0.8 in               | 750 ms        |
|  7.5  | 0 | 50  | 7    | 0.7 in               | 790 ms        |
*/

DynamicPID angularPID_15{.pid = PID{2.8, 0, 2.5}, .minThreshold = 0, .maxThreshold = 23};
DynamicPID angularPID_30{.pid = PID{1.75, 0, 3.0}, .minThreshold = 23, .maxThreshold = 37};
DynamicPID angularPID_45{.pid = PID{1.5, 0, 5.25}, .minThreshold = 37, .maxThreshold = 55};
DynamicPID angularPID_60{.pid = PID{1.45, 0, 7.25}, .minThreshold = 55, .maxThreshold = 75};
DynamicPID angularPID_90{.pid = PID{1.5, 0, 9.0}, .minThreshold = 75, .maxThreshold = 110};
DynamicPID angularPID_120{.pid = PID{1.6, 0, 11}, .minThreshold = 110, .maxThreshold = 140};
DynamicPID angularPID_180{.pid = PID{1.6, 0, 11.5}, .minThreshold = 140, .maxThreshold = 360};

PID curvePID{3, 0, 10};
PID swingPID{1.9, 0, 10};

// when to exit in turning movements

// 1 200, 3 500

ExitCondition angularSmallExit{
    0.3, // small error range, in degrees
    10,  // small error range timeout, in milliseconds
};
ExitCondition angularLargeExit{
    1, // large error range, in degrees
    50 // large error range timeout, in milliseconds
};
ExitCondition angularVeryLargeExit{
    4,  // large error range, in degrees
    200 // large error range timeout, in milliseconds
};

// when to exit in forward/backward/curve movements

ExitCondition lateralSmallExit{0.5, 300};
ExitCondition lateralLargeExit{2, 600};

// when to exit in swing movements

ExitCondition swingSmallExit{2, 200};
ExitCondition swingLargeExit{5, 300};

// physical configuration of drivetrain

const float trackWidth = 11;
const float wheelDiameter = 3.25;
const float rpm = 450;
const float slew = 7;

TrackingWheel leftMotorsTracking{&leftMotors, wheelDiameter, trackWidth / 2, rpm};
TrackingWheel rightMotorsTracking{&rightMotors, wheelDiameter, trackWidth / 2, rpm};
Odometry drivetrainOdometry{&leftMotorsTracking, &rightMotorsTracking, imu, barc::OdometryType::DRIVETRAIN};

Odometry verticalOnlyOdometry{&verticalWheel, nullptr, imu, barc::OdometryType::VERTICAL_ONLY};

Chassis chassis{
    leftMotors,
    rightMotors,
    trackWidth,
    wheelDiameter,
    rpm,
    twoWheelOdometry,
    {lateralPID},
    {angularPID_15, angularPID_30, angularPID_45, angularPID_60, angularPID_90, angularPID_120, angularPID_180},
    curvePID,
    swingPID,
    lateralLargeExit,
    lateralSmallExit,
    angularVeryLargeExit,
    angularLargeExit,
    angularSmallExit,
    swingLargeExit,
    swingSmallExit,
    slew};

#define SCORER_MOTOR -5
#define ARM_ROTATION -7
#define PTO_PISTON_PORT 'G'

pros::Motor scorerMotor{SCORER_MOTOR, pros::MotorGears::red, pros::MotorUnits::degrees};
pros::Rotation armRotation{ARM_ROTATION};
Piston ptoPiston{{PTO_PISTON_PORT}};

Scorer scorer{scorerMotor, armRotation, ptoPiston};

#define SCORING_PISTON_PORT 'A'

Piston scoringPiston{{SCORING_PISTON_PORT}};

#define LOADER_PISTON_PORT 'H'

Piston loaderPiston{{LOADER_PISTON_PORT}};

#define WING_PISTON_PORT_1 'C'
#define WING_PISTON_PORT_2 'E'

Piston wingPiston{{WING_PISTON_PORT_1, WING_PISTON_PORT_2}};

#define HOOD_PISTON_PORT 'B'

Piston hoodPiston{{HOOD_PISTON_PORT}};

pros::Distance frontDistance{21};