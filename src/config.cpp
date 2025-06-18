#include "barc/trackingWheel.hpp"
#include "main.h"
#include <cmath>

// default alliance color (can be changed on brain)
AllianceColor color = barc::RED;

// auton program to run by default (can be changed on brain)
AutonType autonType = ELIMS;

pros::Controller controller(pros::E_CONTROLLER_MASTER);

#define NEW_ROBOT

// left side of drivetrain motors (negative means reversed)

#ifdef NEW_ROBOT

#define LEFT_MOTOR_PORT_F -13
#define LEFT_MOTOR_PORT_M -12
#define LEFT_MOTOR_PORT_B -11

#else

#define LEFT_MOTOR_PORT_F -10
#define LEFT_MOTOR_PORT_M -9
#define LEFT_MOTOR_PORT_B -8

#endif

pros::MotorGroup leftMotors{
    {LEFT_MOTOR_PORT_F, LEFT_MOTOR_PORT_M, LEFT_MOTOR_PORT_B}, pros::MotorGears::blue, pros::MotorUnits::degrees};

// right side of drivetrain motors

#ifdef NEW_ROBOT

#define RIGHT_MOTOR_PORT_F 16
#define RIGHT_MOTOR_PORT_M 17
#define RIGHT_MOTOR_PORT_B 20

#else

#define RIGHT_MOTOR_PORT_F 20
#define RIGHT_MOTOR_PORT_M 19
#define RIGHT_MOTOR_PORT_B 18

#endif

pros::MotorGroup rightMotors{
    {RIGHT_MOTOR_PORT_F, RIGHT_MOTOR_PORT_M, RIGHT_MOTOR_PORT_B}, pros::MotorGears::blue, pros::MotorUnits::degrees};

// vertical odometry wheel port, diameter, and distance

#ifdef NEW_ROBOT
#define VERTICAL_PORT -8
#else
#define VERTICAL_PORT -6
#endif
#define VERTICAL_WHEEL_DIAMETER 1.99
#define VERTICAL_DISTANCE 0

pros::Rotation vertical{VERTICAL_PORT};
TrackingWheel verticalWheel{&vertical, VERTICAL_WHEEL_DIAMETER, VERTICAL_DISTANCE};

// horizontal odometry wheel port, diameter, and distance

#define HORIZONTAL_PORT -7
#define HORIZONTAL_WHEEL_DIAMETER 1.99
#define HORIZONTAL_DISTANCE 6.5

pros::Rotation horizontal{HORIZONTAL_PORT};
TrackingWheel horizontalWheel{&horizontal, HORIZONTAL_WHEEL_DIAMETER, HORIZONTAL_DISTANCE};

// inertial sensor (IMU_SCALE is how much the imu reports when the robot spins 360 deg)

#define IMU_PORT 5
#define IMU_SCALE 358.7

Inertial imu{IMU_PORT, IMU_SCALE};

Odometry twoWheelOdometry{verticalWheel, horizontalWheel, imu, {}};

// lateralPID = forward/backward movement
// curvePID = curve movement in move to point & move to pose
// angularPID = turning movement
// swingPID = swing movement

PID lateralPID = {9, 0, 50};
PID curvePID{2.5, 0, 9};
PID angularPID{1.7, 0, 9};
PID swingPID{2, 0, 9};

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
                lateralPID,
                angularPID,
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

#ifdef NEW_ROBOT

#define INTAKE_MOTOR_FRONT 9
#define INTAKE_MOTOR_STORAGE -10
#define INTAKE_MOTOR_TOP 2

#else

#define INTAKE_MOTOR_FRONT 13
#define INTAKE_MOTOR_STORAGE -14
#define INTAKE_MOTOR_TOP 15

#endif

pros::Motor intakeMotorFront{INTAKE_MOTOR_FRONT, pros::MotorGears::blue, pros::MotorUnits::degrees};
pros::Motor intakeMotorStorage{INTAKE_MOTOR_STORAGE, pros::MotorGears::green, pros::MotorUnits::degrees};
pros::Motor intakeMotorTop{INTAKE_MOTOR_TOP, pros::MotorGears::green, pros::MotorUnits::degrees};

Intake intake{intakeMotorFront, intakeMotorStorage, intakeMotorTop};

#define INTAKE_PISTON_PORT 'A'

pros::adi::Pneumatics intakePiston{INTAKE_PISTON_PORT, false};

bool intake_piston_enabled = false;

void toggle_intake_piston() { toggle_intake_piston(!intake_piston_enabled); }

void toggle_intake_piston(bool enabled) {
  intake_piston_enabled = enabled;
  intakePiston.set_value(enabled);
}