#include "autons.h"
#include "barc/arm.hpp"
#include "barc/distanceReset.hpp"
#include "config.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include <sys/_intsup.h>

using namespace barc;

void auton::six_three() {
  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 + 8.00f + twoWheelOdometry.getPose().y,
                                   48 - 6.25f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 + 8.00f + twoWheelOdometry.getPose().y,
                                   -48 + 6.25f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  }

  toggle_wing_piston();
  arm.setGoalScorePosition(LONG_GOAL);

  // intake 3-block cluster
  intake.setDirection(INTAKE);
  chassis.moveToPoint(-20.5, 23.5, {.voltMax = 50, .voltMin = 20, .exitRange = 10}).waitUntilDone();
  toggle_loader_piston();
  chassis.moveToPoint(-20.5, 23.5, {.voltMax = 20, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(200);
  toggle_loader_piston();

  // intake 2 center blocks
  chassis.moveToPoint(-8, 43, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  // toggle_loader_piston();
  // chassis.moveDistance(3, {.voltMin = 10, .exitRange = 1, .timeout = 500}).waitUntilDone();
  pros::delay(400);

  // align to goal
  chassis.moveToPoint(-24, 32, {.forwards = false, .voltMin = 10, .exitRange = 1});
  intake.setVoltage(80);
  chassis.waitUntilDistance(10);
  intake.setDirection(OFF);
  intake.setVoltage(127);
  chassis.waitUntilDone();
  pros::delay(100);
  if (side == LEFT) {
    chassis.turnToPoint(-37, 47.5, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-37, 47.5, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.turnToPoint(-37, 48.5, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-37, 48.5, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  }
  pros::delay(100);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);

  // drive back to goal
  chassis.move(-60);
  pros::delay(400);

  // score blocks in the goal
  chassis.move(-20);
  arm.score();
  pros::delay(600);

  // drive to loader
  if (side == LEFT) {
    chassis.moveToPoint(-46, 47.5, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveToPoint(-46, 48.5, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  }
  toggle_loader_piston();
  pros::delay(100);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);

  // intake from loader
  intake.setDirection(INTAKE);
  chassis.move(65);
  pros::delay(600);
  chassis.move(0);
  if (side == LEFT) {
    pros::delay(200);
  } else {
    pros::delay(250);
  }

  if (side == RIGHT) {
    // move to middle
    chassis.move(-50);
    pros::delay(350);
    intake.setDirection(INTAKE);
    chassis.moveToPoint(-24, 24, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1});
    pros::delay(500);
    toggle_loader_piston();
    chassis.waitUntilDone();

    // score 4 blocks in middle goal
    chassis.turnToPoint(-15.25, 15, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-15.25, 15, {.voltMin = 60, .exitRange = 1});
    pros::delay(150);
    intake.move(INTAKE);
    chassis.waitUntilDone();

    // score into goal
    chassis.turnToHeading(135, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    intake.setVoltage(60);
    intake.setDirection(OUTTAKE);

    chassis.move(-10);
    pros::delay(600);
    // chassis.move(50);
    // pros::delay(300);

    // drive forward at auton end
    while ((overallStopwatch.get() / 1000.0) < 14.75) {
      pros::delay(10);
    }

    chassis.move(-127);
    pros::delay(250);

    intake.move(OFF);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    chassis.move(0);
  } else {
    // drive to upper center goal
    chassis.move(-30);
    pros::delay(300);
    chassis.move(0);
    pros::delay(300);
    chassis.moveToPoint(-10.25, 11.25, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1});
    pros::delay(500);
    toggle_loader_piston();
    chassis.waitUntilDone();

    // move to and score middle
    chassis.turnToHeading(315, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    arm.setGoalScorePosition(barc::MIDDLE_GOAL);
    chassis.move(-40);
    pros::delay(200);
    chassis.move(0);
    arm.score();

    // drive forward at auton end
    while ((overallStopwatch.get() / 1000.0) < 14.8) {
      pros::delay(10);
    }

    chassis.move(40);
    pros::delay(200);

    intake.move(OFF);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    chassis.move(0);
  }

  chassis.move(0);
}