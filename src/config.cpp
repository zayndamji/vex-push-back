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
AutonType autonType = barc::SEVEN_WING;

pros::Controller controller(pros::E_CONTROLLER_MASTER);

// left side of drivetrain motors (negative means reversed)

#define LEFT_MOTOR_PORT_F -8
#define LEFT_MOTOR_PORT_M -9
#define LEFT_MOTOR_PORT_B -10

pros::MotorGroup leftMotors{
    {LEFT_MOTOR_PORT_F, LEFT_MOTOR_PORT_M, LEFT_MOTOR_PORT_B}, pros::MotorGears::blue, pros::MotorUnits::degrees};

// right side of drivetrain motors

#define RIGHT_MOTOR_PORT_F 1
#define RIGHT_MOTOR_PORT_M 2
#define RIGHT_MOTOR_PORT_B 3

pros::MotorGroup rightMotors{
    {RIGHT_MOTOR_PORT_F, RIGHT_MOTOR_PORT_M, RIGHT_MOTOR_PORT_B}, pros::MotorGears::blue, pros::MotorUnits::degrees};

// vertical odometry wheel port, diameter, and distance

#define VERTICAL_PORT 6
#define VERTICAL_WHEEL_DIAMETER 2
#define VERTICAL_DISTANCE 0.25

pros::Rotation vertical{VERTICAL_PORT};
TrackingWheel verticalWheel{&vertical, VERTICAL_WHEEL_DIAMETER, VERTICAL_DISTANCE};

// horizontal odometry wheel port, diameter, and distance

#define HORIZONTAL_PORT -5
#define HORIZONTAL_WHEEL_DIAMETER 2
#define HORIZONTAL_DISTANCE -2.375

pros::Rotation horizontal{HORIZONTAL_PORT};
TrackingWheel horizontalWheel{&horizontal, HORIZONTAL_WHEEL_DIAMETER, HORIZONTAL_DISTANCE};

// inertial sensor (IMU_SCALE is how much the imu reports when the robot spins 360 deg)

#define IMU_PORT 18
// #define IMU_SCALE 359.802 // old
// #define IMU_SCALE 360.398 // intermediate
#define IMU_SCALE 360.29288 // new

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
    verticalOnlyOdometry,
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

#define INTAKE_MOTOR_LEFT 11
#define INTAKE_MOTOR_RIGHT -12

pros::Motor intakeMotorLeft{INTAKE_MOTOR_LEFT, pros::MotorGears::green, pros::MotorUnits::degrees};
pros::Motor intakeMotorRight{INTAKE_MOTOR_RIGHT, pros::MotorGears::green, pros::MotorUnits::degrees};

Intake intake{intakeMotorLeft, intakeMotorRight};

#define ARM_MOTOR 20
#define ARM_ROTATION -19

pros::Motor armMotor{ARM_MOTOR, pros::MotorGears::red, pros::MotorUnits::degrees};
pros::Rotation armRotation{ARM_ROTATION};

Arm arm{armMotor, armRotation, intake};

#define SCORING_PISTON_PORT 'A'

pros::adi::Pneumatics scoringPiston{SCORING_PISTON_PORT, false};

bool scoring_piston_enabled = false;

void toggle_scoring_piston() { toggle_scoring_piston(!scoring_piston_enabled); }

void toggle_scoring_piston(bool enabled) {
  if (scoring_piston_enabled == enabled) {
    return;
  }

  scoring_piston_enabled = enabled;
  scoringPiston.set_value(enabled);
  logMessage(barc::DEBUG, "Scoring piston set to %d.\n", enabled);
}

#define LOADER_PISTON_PORT 'B'

pros::adi::Pneumatics loaderPiston{LOADER_PISTON_PORT, false};

bool loader_piston_enabled = false;

void toggle_loader_piston() { toggle_loader_piston(!loader_piston_enabled); }

void toggle_loader_piston(bool enabled) {
  if (loader_piston_enabled == enabled) {
    return;
  }

  loader_piston_enabled = enabled;
  loaderPiston.set_value(enabled);
  logMessage(barc::DEBUG, "Loader piston set to %d.\n", enabled);
}

#define WING_PISTON_PORT_1 'C'
#define WING_PISTON_PORT_2 'E'

pros::adi::Pneumatics wingPiston1{WING_PISTON_PORT_1, false};
pros::adi::Pneumatics wingPiston2{WING_PISTON_PORT_2, false};

bool wing_piston_enabled = false;

void toggle_wing_piston() { toggle_wing_piston(!wing_piston_enabled); }

void toggle_wing_piston(bool enabled) {
  if (wing_piston_enabled == enabled) {
    return;
  }

  wing_piston_enabled = enabled;
  wingPiston1.set_value(enabled);
  wingPiston2.set_value(enabled);
  logMessage(barc::DEBUG, "Wing piston set to %d.\n", enabled);
}

#define HOOD_PISTON_PORT 'D'

pros::adi::Pneumatics hoodPiston{HOOD_PISTON_PORT, false};

bool hood_piston_enabled = false;

void toggle_hood_piston() { toggle_hood_piston(!hood_piston_enabled); }

void toggle_hood_piston(bool enabled) {
  if (hood_piston_enabled == enabled) {
    return;
  }

  hood_piston_enabled = enabled;
  hoodPiston.set_value(enabled);
  logMessage(barc::DEBUG, "Hood piston set to %d.\n", enabled);
}

pros::Distance frontDistance{17};
pros::Distance leftDistance{15};
pros::Distance rightDistance{16};