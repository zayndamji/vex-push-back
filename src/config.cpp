#include "barc/intake.hpp"
#include "main.h"
#include <cmath>

AllianceColor color = barc::RED;
AutonType autonType = POSITIVE;
MatchType matchType = ELIMS;
RiskLevel riskLevel = SAFE;
bool withAllianceStake = true;

pros::Controller controller(pros::E_CONTROLLER_MASTER);

#define LEFT_MOTOR_PORT_F -1
#define LEFT_MOTOR_PORT_M -2
#define LEFT_MOTOR_PORT_B -3

pros::MotorGroup leftMotors{{LEFT_MOTOR_PORT_F, LEFT_MOTOR_PORT_M, LEFT_MOTOR_PORT_B},
                            pros::MotorGears::blue,
                            pros::MotorUnits::degrees};

#define RIGHT_MOTOR_PORT_F 4
#define RIGHT_MOTOR_PORT_M 5
#define RIGHT_MOTOR_PORT_B 6

pros::MotorGroup rightMotors{{RIGHT_MOTOR_PORT_F, RIGHT_MOTOR_PORT_M, RIGHT_MOTOR_PORT_B},
                             pros::MotorGears::blue,
                             pros::MotorUnits::degrees};

#define VERTICAL_PORT 13
#define VERTICAL_WHEEL_DIAMETER 1.99
#define VERTICAL_DISTANCE -0.385

pros::Rotation vertical{VERTICAL_PORT};
TrackingWheel verticalWheel{&vertical, VERTICAL_WHEEL_DIAMETER, VERTICAL_DISTANCE};

#define HORIZONTAL_PORT 12
#define HORIZONTAL_WHEEL_DIAMETER 1.99
#define HORIZONTAL_DISTANCE -3.5

pros::Rotation horizontal{HORIZONTAL_PORT};
TrackingWheel horizontalWheel{&horizontal, HORIZONTAL_WHEEL_DIAMETER, HORIZONTAL_DISTANCE};

#define IMU_PORT 11

Inertial imu{IMU_PORT, 360.27074483039};

#define FRONT_DISTANCE_PORT 14
pros::Distance front_distance{FRONT_DISTANCE_PORT};

#define LEFT_DISTANCE_PORT 16

pros::Distance left_distance{LEFT_DISTANCE_PORT};
DistanceOdometry leftDistanceOdometry{left_distance, 270, 24.125, 6.25};

#define RIGHT_DISTANCE_PORT 15

pros::Distance right_distance{RIGHT_DISTANCE_PORT};
DistanceOdometry rightDistanceOdometry{right_distance, 90, 24.125, 6.25};

Odometry twoWheelOdometry{
    verticalWheel, horizontalWheel, imu, {&leftDistanceOdometry, &rightDistanceOdometry}};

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

const float trackWidth = 12.375;
const float wheelDiameter = 2.75;
const float rpm = 450;
const float slew = 15;

Chassis chassis{
    leftMotors,       rightMotors,      trackWidth,       wheelDiameter, rpm,
    twoWheelOdometry, lateralPID,       angularPID,       curvePID,      lateralLargeExit,
    lateralSmallExit, angularLargeExit, angularSmallExit, slew};

#define INTAKE_PORT_1 -8
#define INTAKE_PORT_2 18
#define INTAKE_OPTICAL_PORT 7
#define INTAKE_PISTON_PORT 'D'

pros::MotorGroup intakeMotors{
    {INTAKE_PORT_1, INTAKE_PORT_2}, pros::MotorGears::blue, pros::MotorUnits::degrees};
pros::Optical intakeOptical{INTAKE_OPTICAL_PORT};
pros::adi::Pneumatics intakePiston{INTAKE_PISTON_PORT, false};
Intake intake{intakeMotors, intakeOptical, intakePiston};

bool intake_piston_enabled = false;

void toggle_intake_piston() { toggle_intake_piston(!intake_piston_enabled); }

void toggle_intake_piston(bool enabled) {
  intake_piston_enabled = enabled;
  intakePiston.set_value(enabled);
}

#define ARM_PORT_1 10
#define ARM_PORT_2 -20
#define ARM_ROTATION_PORT -9

pros::MotorGroup armMotors{
    {ARM_PORT_1, ARM_PORT_2}, pros::MotorGears::green, pros::MotorUnits::degrees};
pros::Rotation armRotation{ARM_ROTATION_PORT};
Arm arm{armMotors, armRotation, intake};

#define CLAMP_PORT 'G'

pros::adi::Pneumatics clamp{CLAMP_PORT, false};
bool clamp_enabled = false;

void toggle_clamp() { toggle_clamp(!clamp_enabled); }

void toggle_clamp(bool enabled) {
  clamp_enabled = enabled;
  clamp.set_value(enabled);
}

#define DOINKER_PORT 'F'

pros::adi::Pneumatics doinker{DOINKER_PORT, false};
bool doinker_enabled = false;

void toggle_doinker() { toggle_doinker(!doinker_enabled); }

void toggle_doinker(bool enabled) {
  doinker_enabled = enabled;
  doinker.set_value(enabled);
}

#define ODOM_LIFT_PORT 'B'

pros::adi::Pneumatics odom_lift{ODOM_LIFT_PORT, false};
bool odom_lift_enabled = false;

void toggle_odom_lift() { toggle_odom_lift(!odom_lift_enabled); }

void toggle_odom_lift(bool enabled) {
  odom_lift_enabled = enabled;
  odom_lift.set_value(enabled);
}

#define YOINKER_PORT 'H'

pros::adi::Pneumatics yoinker{YOINKER_PORT, false};
bool yoinker_enabled = false;

void toggle_yoinker() { toggle_yoinker(!yoinker_enabled); }

void toggle_yoinker(bool enabled) {
  yoinker_enabled = enabled;
  yoinker.set_value(enabled);
}