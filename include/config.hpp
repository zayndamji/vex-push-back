#pragma once

#include "barc/api.hpp"
#include "barc/chassis.hpp"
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

extern barc::PID curvePID;
extern barc::PID swingPID;

extern barc::Odometry twoWheelOdometry;

extern pros::Rotation horizontal;
extern pros::Rotation vertical;

extern barc::TrackingWheel horizontalWheel;
extern barc::TrackingWheel verticalWheel;

extern barc::Intake intake;
extern barc::Arm arm;

extern pros::adi::Pneumatics scoringPiston;
void toggle_scoring_piston();
void toggle_scoring_piston(bool enabled);
extern bool scoring_piston_enabled;

extern pros::adi::Pneumatics loaderPiston;
void toggle_loader_piston();
void toggle_loader_piston(bool enabled);
extern bool loader_piston_enabled;

extern pros::adi::Pneumatics wingPiston1;
extern pros::adi::Pneumatics wingPiston2;
void toggle_wing_piston();
void toggle_wing_piston(bool enabled);
extern bool wing_piston_enabled;

extern pros::adi::Pneumatics hoodPiston;
void toggle_hood_piston();
void toggle_hood_piston(bool enabled);
extern bool hood_piston_enabled;

extern pros::Distance frontDistance;
extern pros::Distance leftDistance;
extern pros::Distance rightDistance;