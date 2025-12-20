#include "autons.h"
#include "barc/distanceReset.hpp"
#include "config.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include <sys/_intsup.h>

using namespace barc;

void auton::six_three() {
  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 + 7.25f + twoWheelOdometry.getPose().y,
                                   48 - 6.25f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 + 7.25f + twoWheelOdometry.getPose().y,
                                   -48 + 6.25f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  }

  toggle_wing_piston1();
  toggle_wing_piston2();

  // intake 3-block cluster
  intake.setDirection(INTAKE);
  chassis.moveToPoint(-24, 23, {.voltMax = 80, .voltMin = 10, .exitRange = 16}).waitUntilDone();
  chassis.moveToPoint(-24, 23, {.voltMax = 20, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake 2 center blocks
  chassis.moveToPoint(-10, 41.25, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  // toggle_loader_piston();
  chassis.moveDistance(3, {.voltMin = 10, .exitRange = 1, .timeout = 500}).waitUntilDone();
  pros::delay(200);

  // align to goal
  chassis.moveToPoint(-24, 34, {.forwards = false, .voltMin = 60, .exitRange = 1}).waitUntilDone();
  // toggle_loader_piston();
  if (side == LEFT) {
    chassis.moveToPoint(-38, 48, {.forwards = false, .voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveToPoint(-38, 49.25, {.forwards = false, .voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  }
  pros::delay(100);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score 6 blocks in the goal
  chassis.move(-60);
  pros::delay(400);
  chassis.move(-40);
  pros::delay(200);
  chassis.move(-25);
  // intake.setDirection(SCORE);
  pros::delay(1900);
  distanceResetRight(chassis.getOdometry(), rightFrontDistance);

  // drive to loader
  if (side == LEFT) {
    chassis.moveToPoint(-46, 47.25, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveToPoint(-46, 47.25, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  }
  toggle_loader_piston();
  pros::delay(100);
  chassis.turnToHeading(270, {.voltMax = 70, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);

  // intake from loader
  intake.setDirection(INTAKE);
  chassis.move(70);
  pros::delay(500);
  chassis.move(0);
  pros::delay(400);

  if (side == RIGHT) {
    // move to middle
    chassis.move(-50);
    pros::delay(350);
    intake.setDirection(INTAKE);
    chassis.moveToPoint(-21.5, 24, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1});
    pros::delay(500);
    toggle_loader_piston();
    chassis.waitUntilDone();

    // score 4 blocks in middle goal
    chassis.turnToPoint(-13.5, 16.5, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-13.5, 16.5, {.voltMin = 60, .exitRange = 1});
    // intake.move(SCORE);
    pros::delay(150);
    intake.move(INTAKE);
    chassis.waitUntilDone();

    // score into goal
    chassis.turnToHeading(135, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    // intake.setFrontVoltage(90);
    intake.setDirection(OUTTAKE);

    // drive forward at auton end
    while ((overallStopwatch.get() / 1000.0) < 14.75) {
      pros::delay(10);
    }

    chassis.move(-127);
    pros::delay(250);

    intake.move(OFF);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    chassis.move(0);
    toggle_scoring_piston();
  } else {
    // drive to upper center goal
    chassis.move(-30);
    pros::delay(300);
    intake.setDirection(OFF);
    chassis.moveToPoint(-15, 14, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1});
    pros::delay(500);
    toggle_loader_piston();
    chassis.waitUntilDone();

    // move to and score middle
    chassis.turnToHeading(315, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    toggle_scoring_piston();
    // intake.setDirection(SCORE_MIDDLE);
    chassis.move(-40);
    pros::delay(300);
    chassis.move(-10);

    // drive forward at auton end
    while ((overallStopwatch.get() / 1000.0) < 14.6) {
      pros::delay(10);
    }

    chassis.move(127);
    pros::delay(400);

    intake.move(OFF);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    chassis.move(0);
    toggle_scoring_piston();
  }

  chassis.move(0);
}