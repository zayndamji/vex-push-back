#include "config.hpp"
#include "barc/allianceColor.hpp"
#include "barc/log.hpp"
#include "barc/odom.hpp"
#include "barc/pid.hpp"
#include "barc/trackingWheel.hpp"
#include "main.h"
#include "pros/distance.hpp"
#include "pros/optical.hpp"
#include <atomic>
#include <cmath>

// default alliance color (can be changed on brain)
AllianceColor color = barc::RED;

// side of field to run auton (can be changed on brain)
AutonSide side = barc::LEFT;

// wing configuration (can be changed on brain)
WingConfiguration wingConfig = barc::DISABLED;

// auton program to run by default (can be changed on brain)
AutonType autonType = barc::SOLO_AWP_SAFE;

pros::Controller controller(pros::E_CONTROLLER_MASTER);

// left side of drivetrain motors (negative means reversed)

#define LEFT_MOTOR_PORT_F -7
#define LEFT_MOTOR_PORT_M -5
#define LEFT_MOTOR_PORT_B -6

pros::MotorGroup leftMotors{{
                                LEFT_MOTOR_PORT_F,
                                LEFT_MOTOR_PORT_M,
                                LEFT_MOTOR_PORT_B,
                            },
                            pros::MotorGears::blue,
                            pros::MotorUnits::degrees};

// right side of drivetrain motors

#define RIGHT_MOTOR_PORT_F 1
#define RIGHT_MOTOR_PORT_M 2
#define RIGHT_MOTOR_PORT_B 18

pros::MotorGroup rightMotors{{
                                 RIGHT_MOTOR_PORT_F,
                                 RIGHT_MOTOR_PORT_M,
                                 RIGHT_MOTOR_PORT_B,
                             },
                             pros::MotorGears::blue,
                             pros::MotorUnits::degrees};

// vertical odometry wheel port, diameter, and distance

#define VERTICAL_PORT 4
#define VERTICAL_WHEEL_DIAMETER 2
#define VERTICAL_DISTANCE -0.375

pros::Rotation vertical{VERTICAL_PORT};
TrackingWheel verticalWheel{&vertical, VERTICAL_WHEEL_DIAMETER, VERTICAL_DISTANCE};

// horizontal odometry wheel port, diameter, and distance

#define HORIZONTAL_PORT -3
#define HORIZONTAL_WHEEL_DIAMETER 2
#define HORIZONTAL_DISTANCE -2.375

pros::Rotation horizontal{HORIZONTAL_PORT};
TrackingWheel horizontalWheel{&horizontal, HORIZONTAL_WHEEL_DIAMETER, HORIZONTAL_DISTANCE};

// inertial sensor (IMU_SCALE is how much the imu reports when the robot spins 360 deg)

#define IMU_PORT 20
// #define IMU_SCALE 359.802 // v1
// #define IMU_SCALE 360.398 // v2
// #define IMU_SCALE 360.29288 // v3
// #define IMU_SCALE 359.4386 // v4
#define IMU_SCALE 360.0
// testing

Inertial imu{IMU_PORT, IMU_SCALE};

Odometry twoWheelOdometry{&verticalWheel, &horizontalWheel, imu, barc::OdometryType::VERTICAL_HORIZONTAL};

// lateralPID = forward/backward movement
// curvePID = curve movement in move to point & move to pose
// angularPID = turning movement
// swingPID = swing movement

// PID constants
DynamicPID lateralPID_2ft{.pid = PID{10, 0, 60}, .minThreshold = 0, .maxThreshold = 30};
DynamicPID lateralPID_4ft{.pid = PID{7, 0, 60}, .minThreshold = 30, .maxThreshold = 200};

DynamicPID angularPID_15{.pid = PID{2.3, 0, 2.5}, .minThreshold = 0, .maxThreshold = 23};
DynamicPID angularPID_30{.pid = PID{1.43, 0, 2.0}, .minThreshold = 23, .maxThreshold = 37};
DynamicPID angularPID_45{.pid = PID{1.43, 0, 5.5}, .minThreshold = 37, .maxThreshold = 55};
DynamicPID angularPID_60{.pid = PID{1.53, 0, 7.5}, .minThreshold = 55, .maxThreshold = 75};
DynamicPID angularPID_90{.pid = PID{1.6, 0, 9.0}, .minThreshold = 75, .maxThreshold = 110};
DynamicPID angularPID_120{.pid = PID{1.75, 0, 11}, .minThreshold = 110, .maxThreshold = 140};
DynamicPID angularPID_180{.pid = PID{1.6, 0, 10.4}, .minThreshold = 140, .maxThreshold = 360};

PID curvePID{5.0, 0, 10};
PID swingPID{3.0, 0, 10};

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
    5,  // large error range, in degrees
    250 // large error range timeout, in milliseconds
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
const float slew = 10;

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
    {lateralPID_2ft, lateralPID_4ft},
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

#define INTAKE_MOTOR_L -12
#define INTAKE_MOTOR_R 11
#define ARM_MOTOR 17
#define ARM_ROTATION -19

pros::MotorGroup intakeMotors{{INTAKE_MOTOR_L, INTAKE_MOTOR_R}, pros::MotorGears::green, pros::MotorUnits::degrees};
pros::Motor armMotor{ARM_MOTOR, pros::MotorGears::red, pros::MotorUnits::degrees};
pros::Rotation armRotation{ARM_ROTATION};

Scorer scorer{intakeMotors, armMotor, armRotation};

#define SCORING_PISTON_PORT 'D'

Piston scoringPiston{{SCORING_PISTON_PORT}};

#define LOADER_PISTON_PORT 'A'

Piston loaderPiston{{LOADER_PISTON_PORT}};

#define WING_PISTON_PORT_1 'E'
#define WING_PISTON_PORT_2 'B'

Piston wingPiston{{WING_PISTON_PORT_1, WING_PISTON_PORT_2}};

#define HOOD_PISTON_PORT 'C'

Piston hoodPiston{{HOOD_PISTON_PORT}};

pros::Distance frontDistance{8};