#pragma once

#include "barc/arm.hpp"
#include "barc/chassis.hpp"
#include "barc/distance.hpp"
#include "barc/imu.hpp"
#include "barc/intake.hpp"
#include "barc/pid.hpp"
#include "barc/stopwatch.h"
#include "pros/adi.hpp"
#include "pros/distance.hpp"
#include "pros/imu.hpp"
#include "pros/motor_group.hpp"

extern barc::Stopwatch overallStopwatch;

extern pros::Controller controller;

extern pros::MotorGroup leftMotors;
extern pros::MotorGroup rightMotors;
extern barc::Inertial imu;

extern barc::Chassis chassis;

extern barc::Odometry twoWheelOdometry;

extern barc::Intake intake;

extern barc::Arm arm;

void toggle_intake_piston();
void toggle_intake_piston(bool enabled);

void toggle_clamp();
void toggle_clamp(bool enabled);

void toggle_doinker();
void toggle_doinker(bool enabled);

void toggle_odom_lift();
void toggle_odom_lift(bool enabled);

extern bool yoinker_enabled;
void toggle_yoinker();
void toggle_yoinker(bool enabled);

extern barc::DistanceOdometry leftDistanceOdometry;
extern barc::DistanceOdometry rightDistanceOdometry;
extern pros::Distance front_distance;

extern barc::PID lateralPID;

extern pros::Rotation horizontal;
extern pros::Rotation vertical;

extern barc::TrackingWheel horizontalWheel;
extern barc::TrackingWheel verticalWheel;

extern pros::MotorGroup intakeMotors;