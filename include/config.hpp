#pragma once

#include "barc/api.hpp"
#include "barc/chassis.hpp"
#include "barc/distanceOdometry.hpp"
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

extern pros::adi::Pneumatics scoringPiston;
void toggle_scoring_piston();
void toggle_scoring_piston(bool enabled);
extern bool scoring_piston_enabled;

extern pros::adi::Pneumatics loaderPiston;
void toggle_loader_piston();
void toggle_loader_piston(bool enabled);
extern bool loader_piston_enabled;

extern pros::adi::Pneumatics wingPiston1;
void toggle_wing_piston1();
void toggle_wing_piston1(bool enabled);
extern bool wing_piston1_enabled;

extern pros::adi::Pneumatics wingPiston2;
void toggle_wing_piston2();
void toggle_wing_piston2(bool enabled);
extern bool wing_piston2_enabled;

extern pros::adi::Pneumatics parkPiston;
void toggle_park_piston();
void toggle_park_piston(bool enabled);
extern bool park_piston_enabled;

extern pros::Distance frontDistance;
extern pros::Distance rightFrontDistance;
extern pros::Distance rightBackDistance;