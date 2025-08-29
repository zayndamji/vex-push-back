#include "barc/allianceColor.hpp"
#include "barc/log.hpp"
#include "barc/pid.hpp"
#include "barc/trackingWheel.hpp"
#include "main.h"
#include "pros/optical.hpp"
#include <cmath>

// default alliance color (can be changed on brain)
AllianceColor color = barc::RED;

// side of field to run auton (can be changed on brain)
AutonSide side = barc::LEFT;

// auton program to run by default (can be changed on brain)
AutonType autonType = barc::FOUR_PLUS_THREE;

pros::Controller controller(pros::E_CONTROLLER_MASTER);

// left side of drivetrain motors (negative means reversed)

#define LEFT_MOTOR_PORT_F -13
#define LEFT_MOTOR_PORT_M -12
#define LEFT_MOTOR_PORT_B -11

pros::MotorGroup leftMotors{
    {LEFT_MOTOR_PORT_F, LEFT_MOTOR_PORT_M, LEFT_MOTOR_PORT_B}, pros::MotorGears::blue, pros::MotorUnits::degrees};

// right side of drivetrain motors

#define RIGHT_MOTOR_PORT_F 16
#define RIGHT_MOTOR_PORT_M 3
#define RIGHT_MOTOR_PORT_B 20

pros::MotorGroup rightMotors{
    {RIGHT_MOTOR_PORT_F, RIGHT_MOTOR_PORT_M, RIGHT_MOTOR_PORT_B}, pros::MotorGears::blue, pros::MotorUnits::degrees};

// vertical odometry wheel port, diameter, and distance

#define VERTICAL_PORT -6
#define VERTICAL_WHEEL_DIAMETER 1.995
#define VERTICAL_DISTANCE 0.25

pros::Rotation vertical{VERTICAL_PORT};
TrackingWheel verticalWheel{&vertical, VERTICAL_WHEEL_DIAMETER, VERTICAL_DISTANCE};

// horizontal odometry wheel port, diameter, and distance

#define HORIZONTAL_PORT -5
#define HORIZONTAL_WHEEL_DIAMETER 1.995
#define HORIZONTAL_DISTANCE -4.375

pros::Rotation horizontal{HORIZONTAL_PORT};
TrackingWheel horizontalWheel{&horizontal, HORIZONTAL_WHEEL_DIAMETER, HORIZONTAL_DISTANCE};

// inertial sensor (IMU_SCALE is how much the imu reports when the robot spins 360 deg)

#define IMU_PORT 15
#define IMU_SCALE 359

Inertial imu{IMU_PORT, IMU_SCALE};

Odometry twoWheelOdometry{verticalWheel, horizontalWheel, imu, {}};

// lateralPID = forward/backward movement
// curvePID = curve movement in move to point & move to pose
// angularPID = turning movement
// swingPID = swing movement

// PID constants
DynamicPID lateralPID{{7.5, 0, 50}};
/*
|  P    | I | D   | Slew | Drift After Stopping | Time for 24in |
|-------|---|-----|------|----------------------|---------------|
|  9    | 0 | 50  | 10   | 1.5 in               | 660 ms        |
|  9    | 0 | 50  | 5    | 1.5 in               | 700 ms        |
|  8    | 0 | 50  | 10   | 1.0 in               | 700 ms        |
|  8    | 0 | 50  | 7    | 1.0 in               | 720 ms        |
|  8    | 0 | 50  | 5    | 1.0 in               | 760 ms        |
|  7.5  | 0 | 50  | 10   | 0.9 in               | 740 ms        |  // option chosen
|  7.5  | 0 | 50  | 7    | 0.8 in               | 760 ms        |
|  7.5  | 0 | 50  | 5    | 0.8 in               | 790 ms        |
*/

DynamicPID angularPIDShort{.pid = PID{1.35, 0, 9}, .minThreshold = 0, .maxThreshold = 120};  // shorter turns
DynamicPID angularPIDLong{.pid = PID{1.4, 0, 11}, .minThreshold = 121, .maxThreshold = 360}; // longer turns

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
const float slew = 10;

TrackingWheel leftMotorsTracking{&leftMotors, wheelDiameter, trackWidth / 2, rpm};
TrackingWheel fakeHorizontalTracker{};
Odometry leftDrivetrainOdometry{leftMotorsTracking, fakeHorizontalTracker, imu, {}};

Odometry leftDrivePlusHorizOdometry{leftMotorsTracking, horizontalWheel, imu, {}};

Chassis chassis{leftMotors,
                rightMotors,
                trackWidth,
                wheelDiameter,
                rpm,
                twoWheelOdometry,
                {lateralPID},
                {angularPIDShort, angularPIDLong},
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

#define INTAKE_MOTOR_FRONT 9
#define INTAKE_MOTOR_STORAGE -10
#define INTAKE_MOTOR_TOP 2

pros::Motor intakeMotorFront{INTAKE_MOTOR_FRONT, pros::MotorGears::blue, pros::MotorUnits::degrees};
pros::Motor intakeMotorStorage{INTAKE_MOTOR_STORAGE, pros::MotorGears::green, pros::MotorUnits::degrees};
pros::Motor intakeMotorTop{INTAKE_MOTOR_TOP, pros::MotorGears::green, pros::MotorUnits::degrees};

#define INTAKE_OPTICAL 1

pros::Optical intakeOptical{INTAKE_OPTICAL};

Intake intake{intakeMotorFront, intakeMotorStorage, intakeMotorTop, intakeOptical};

#define INTAKE_PISTON_PORT 'A'

pros::adi::Pneumatics intakePiston{INTAKE_PISTON_PORT, false};

bool intake_piston_enabled = false;

void toggle_intake_piston() { toggle_intake_piston(!intake_piston_enabled); }

void toggle_intake_piston(bool enabled) {
  intake_piston_enabled = enabled;
  intakePiston.set_value(enabled);
  logMessage(barc::DEBUG, "Intake piston set to %d.\n", enabled);
}

#define ALIGNER_PISTON_PORT 'B'

pros::adi::Pneumatics alignerPiston{ALIGNER_PISTON_PORT, false};

bool aligner_piston_enabled = false;

void toggle_aligner_piston() { toggle_aligner_piston(!aligner_piston_enabled); }

void toggle_aligner_piston(bool enabled) {
  aligner_piston_enabled = enabled;
  alignerPiston.set_value(enabled);
  logMessage(barc::DEBUG, "Aligner piston set to %d.\n", enabled);
}