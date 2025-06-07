#include "barc/intake.hpp"
#include "main.h"
#include <cmath>

AllianceColor color = barc::RED;
AutonType autonType = POSITIVE;
MatchType matchType = ELIMS;
RiskLevel riskLevel = SAFE;
bool withAllianceStake = true;

pros::Controller controller(pros::E_CONTROLLER_MASTER);

#define LEFT_MOTOR_PORT_F -10
#define LEFT_MOTOR_PORT_M -9
#define LEFT_MOTOR_PORT_B -8

pros::MotorGroup leftMotors{{LEFT_MOTOR_PORT_F, LEFT_MOTOR_PORT_M, LEFT_MOTOR_PORT_B},
                            pros::MotorGears::blue,
                            pros::MotorUnits::degrees};

#define RIGHT_MOTOR_PORT_F 20
#define RIGHT_MOTOR_PORT_M 19
#define RIGHT_MOTOR_PORT_B 18

pros::MotorGroup rightMotors{{RIGHT_MOTOR_PORT_F, RIGHT_MOTOR_PORT_M, RIGHT_MOTOR_PORT_B},
                             pros::MotorGears::blue,
                             pros::MotorUnits::degrees};

#define VERTICAL_PORT -6
#define VERTICAL_WHEEL_DIAMETER 1.99
#define VERTICAL_DISTANCE 0

pros::Rotation vertical{VERTICAL_PORT};
TrackingWheel verticalWheel{&vertical, VERTICAL_WHEEL_DIAMETER, VERTICAL_DISTANCE};

#define HORIZONTAL_PORT -7
#define HORIZONTAL_WHEEL_DIAMETER 1.99
#define HORIZONTAL_DISTANCE 6.5

pros::Rotation horizontal{HORIZONTAL_PORT};
TrackingWheel horizontalWheel{&horizontal, HORIZONTAL_WHEEL_DIAMETER, HORIZONTAL_DISTANCE};

#define IMU_PORT 5

Inertial imu{IMU_PORT, 358.7};

Odometry twoWheelOdometry{verticalWheel, horizontalWheel, imu, {}};

PID lateralPID = {10.5, 0, 44};
PID curvePID{3, 0, 9};
PID angularPID{1.7, 0, 8};

ExitCondition angularSmallExit{
    2,   // small error range, in degrees
    200, // small error range timeout, in milliseconds
};
ExitCondition angularLargeExit{
    10, // large error range, in degrees
    300 // large error range timeout, in milliseconds
};
ExitCondition lateralSmallExit{0.5, 300};
ExitCondition lateralLargeExit{2, 600};

const float trackWidth = 11;
const float wheelDiameter = 3.25;
const float rpm = 450;
const float slew = 10;

Chassis chassis{
    leftMotors,       rightMotors,      trackWidth,       wheelDiameter, rpm,
    twoWheelOdometry, lateralPID,       angularPID,       curvePID,      lateralLargeExit,
    lateralSmallExit, angularLargeExit, angularSmallExit, slew};
