#pragma once

#include "barc/api.hpp"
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

extern barc::DynamicPID lateralPID;
extern barc::DynamicPID angularPIDShort;
extern barc::DynamicPID angularPIDLong;

extern barc::PID curvePID;
extern barc::PID swingPID;

extern barc::Odometry twoWheelOdometry;

extern pros::Rotation horizontal;
extern pros::Rotation vertical;

extern barc::TrackingWheel horizontalWheel;
extern barc::TrackingWheel verticalWheel;

extern barc::Intake intake;

extern pros::adi::Pneumatics intakePiston;
void toggle_intake_piston();
void toggle_intake_piston(bool enabled);
extern bool intake_piston_enabled;

extern pros::adi::Pneumatics alignerPiston;
void toggle_aligner_piston();
void toggle_aligner_piston(bool enabled);
extern bool aligner_piston_enabled;