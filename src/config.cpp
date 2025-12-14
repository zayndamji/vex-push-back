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
AutonSide side = barc::LEFT;

// auton program to run by default (can be changed on brain)
AutonType autonType = barc::SIX_THREE;

pros::Controller controller(pros::E_CONTROLLER_MASTER);

// left side of drivetrain motors (negative means reversed)

#define LEFT_MOTOR_PORT_F -10
#define LEFT_MOTOR_PORT_M -9
#define LEFT_MOTOR_PORT_B -8

pros::MotorGroup leftMotors{
    {LEFT_MOTOR_PORT_F, LEFT_MOTOR_PORT_M, LEFT_MOTOR_PORT_B}, pros::MotorGears::blue, pros::MotorUnits::degrees};

// right side of drivetrain motors

#define RIGHT_MOTOR_PORT_F 1
#define RIGHT_MOTOR_PORT_M 2
#define RIGHT_MOTOR_PORT_B 3

pros::MotorGroup rightMotors{
    {RIGHT_MOTOR_PORT_F, RIGHT_MOTOR_PORT_M, RIGHT_MOTOR_PORT_B}, pros::MotorGears::blue, pros::MotorUnits::degrees};

// vertical odometry wheel port, diameter, and distance

#define VERTICAL_PORT -6
#define VERTICAL_WHEEL_DIAMETER 2
#define VERTICAL_DISTANCE 0.4

pros::Rotation vertical{VERTICAL_PORT};
TrackingWheel verticalWheel{&vertical, VERTICAL_WHEEL_DIAMETER, VERTICAL_DISTANCE};

// horizontal odometry wheel port, diameter, and distance

#define HORIZONTAL_PORT 20
#define HORIZONTAL_WHEEL_DIAMETER 2
#define HORIZONTAL_DISTANCE -2.5

pros::Rotation horizontal{HORIZONTAL_PORT};
TrackingWheel horizontalWheel{&horizontal, HORIZONTAL_WHEEL_DIAMETER, HORIZONTAL_DISTANCE};

// inertial sensor (IMU_SCALE is how much the imu reports when the robot spins 360 deg)

#define IMU_PORT 13
// #define IMU_SCALE 359.4282 // original
#define IMU_SCALE 359.802
// #define IMU_SCALE 359.61

Inertial imu{IMU_PORT, IMU_SCALE};

Odometry twoWheelOdometry{&verticalWheel, &horizontalWheel, imu, {}, barc::OdometryType::VERTICAL_HORIZONTAL};

// lateralPID = forward/backward movement
// curvePID = curve movement in move to point & move to pose
// angularPID = turning movement
// swingPID = swing movement

// PID constants
DynamicPID lateralPID{{8.0, 0, 50}};
/*
|  P    | I | D   | Slew | Drift After Stopping | Time for 24in |
|-------|---|-----|------|----------------------|---------------|
|  8.5  | 0 | 50  | 7    | 0.8 in               | 700 ms        |
|  8.0  | 0 | 50  | 10   | 0.7 in               | 720 ms        |
|  8.0  | 0 | 50  | 7    | 0.7 in               | 730 ms        | // option chosen
|  7.5  | 0 | 50  | 10   | 0.6 in               | 770 ms        |
|  7.5  | 0 | 50  | 7    | 0.6 in               | 790 ms        |
*/

DynamicPID angularPID_15{.pid = PID{2.7, 0, 0}, .minThreshold = 0, .maxThreshold = 23};
DynamicPID angularPID_30{.pid = PID{1.55, 0, 1.0}, .minThreshold = 24, .maxThreshold = 35};
DynamicPID angularPID_45{.pid = PID{1.35, 0, 2.0}, .minThreshold = 36, .maxThreshold = 55};
DynamicPID angularPID_60{.pid = PID{1.35, 0, 4.2}, .minThreshold = 56, .maxThreshold = 75};
DynamicPID angularPID_90{.pid = PID{1.35, 0, 5.75}, .minThreshold = 76, .maxThreshold = 110};
DynamicPID angularPID_120{.pid = PID{1.4, 0, 8}, .minThreshold = 111, .maxThreshold = 360};

PID curvePID{2.5, 0, 10};
PID swingPID{1.9, 0, 10};

// when to exit in turning movements

ExitCondition angularSmallExit{
    2,   // small error range, in degrees
    200, // small error range timeout, in milliseconds
};
ExitCondition angularLargeExit{
    10, // large error range, in degrees
    300 // large error range timeout, in milliseconds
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
Odometry drivetrainOdometry{&leftMotorsTracking, &rightMotorsTracking, imu, {}, barc::OdometryType::DRIVETRAIN};

Chassis chassis{leftMotors,
                rightMotors,
                trackWidth,
                wheelDiameter,
                rpm,
                twoWheelOdometry,
                {lateralPID},
                {angularPID_15, angularPID_30, angularPID_45, angularPID_60, angularPID_90, angularPID_120},
                curvePID,
                swingPID,
                lateralLargeExit,
                lateralSmallExit,
                angularLargeExit,
                angularSmallExit,
                swingLargeExit,
                swingSmallExit,
                slew};

// three motor intake

#define INTAKE_MOTOR_FRONT 12
#define INTAKE_MOTOR_TOP 11

pros::Motor intakeMotorFront{INTAKE_MOTOR_FRONT, pros::MotorGears::blue, pros::MotorUnits::degrees};
pros::Motor intakeMotorTop{INTAKE_MOTOR_TOP, pros::MotorGears::green, pros::MotorUnits::degrees};

#define INTAKE_OPTICAL 7

pros::Optical intakeOptical{INTAKE_OPTICAL};

Intake intake{intakeMotorFront, intakeMotorTop, intakeOptical};

#define SCORING_PISTON_PORT 'A'

pros::adi::Pneumatics scoringPiston{SCORING_PISTON_PORT, false};

bool scoring_piston_enabled = false;

void toggle_scoring_piston() { toggle_scoring_piston(!scoring_piston_enabled); }

void toggle_scoring_piston(bool enabled) {
  scoring_piston_enabled = enabled;
  scoringPiston.set_value(enabled);
  logMessage(barc::DEBUG, "Scoring piston set to %d.\n", enabled);
}

#define LOADER_PISTON_PORT 'B'

pros::adi::Pneumatics loaderPiston{LOADER_PISTON_PORT, false};

bool loader_piston_enabled = false;

void toggle_loader_piston() { toggle_loader_piston(!loader_piston_enabled); }

void toggle_loader_piston(bool enabled) {
  loader_piston_enabled = enabled;
  loaderPiston.set_value(enabled);
  logMessage(barc::DEBUG, "Loader piston set to %d.\n", enabled);
}

#define WING_PISTON_PORT_1 'C'

pros::adi::Pneumatics wingPiston1{WING_PISTON_PORT_1, false};

bool wing_piston1_enabled = false;

void toggle_wing_piston1() { toggle_wing_piston1(!wing_piston1_enabled); }

void toggle_wing_piston1(bool enabled) {
  wing_piston1_enabled = enabled;
  wingPiston1.set_value(enabled);
  logMessage(barc::DEBUG, "Wing piston 1 set to %d.\n", enabled);
}

#define WING_PISTON_PORT_2 'E'

pros::adi::Pneumatics wingPiston2{WING_PISTON_PORT_2, false};

bool wing_piston2_enabled = false;

void toggle_wing_piston2() { toggle_wing_piston2(!wing_piston2_enabled); }

void toggle_wing_piston2(bool enabled) {
  wing_piston2_enabled = enabled;
  wingPiston2.set_value(enabled);
  logMessage(barc::DEBUG, "Wing piston 2 set to %d.\n", enabled);
}

#define PARK_PISTON_PORT 'D'

pros::adi::Pneumatics parkPiston{PARK_PISTON_PORT, false};

bool park_piston_enabled = false;

void toggle_park_piston() { toggle_park_piston(!park_piston_enabled); }

void toggle_park_piston(bool enabled) {
  park_piston_enabled = enabled;
  parkPiston.set_value(enabled);
  logMessage(barc::DEBUG, "Park piston set to %d.\n", enabled);
}

pros::Distance frontDistance{17};
pros::Distance rightFrontDistance{15};
pros::Distance rightBackDistance{16};