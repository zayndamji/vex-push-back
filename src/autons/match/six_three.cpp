#include "autons.h"
#include "barc/arm.hpp"
#include "barc/distanceReset.hpp"
#include "barc/util.hpp"
#include "config.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include <sys/_intsup.h>

using namespace barc;

void auton::six_three() {
  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 - 7.00f + chassis.getOdometry().getPose().y,
                                   24 - 6.25f - chassis.getOdometry().getPose().x,
                                   90 + chassis.getOdometry().getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 - 7.00f + chassis.getOdometry().getPose().y,
                                   -24 + 6.25f - chassis.getOdometry().getPose().x,
                                   90 + chassis.getOdometry().getPose().theta},
                                  false);
  }

  toggle_wing_piston();
  arm.setArmTargetGoal(LONG_GOAL);

  // intake 3-block cluster
  arm.setIntakeDirection(INTAKE);
  chassis.moveToPoint(-20.5, 23.5, {.voltMax = 70, .voltMin = 25, .exitRange = 14}).waitUntilDone();
  toggle_loader_piston();
  chassis.moveToPoint(-20.5, 23.5, {.voltMax = 25, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();

  // intake 2 center blocks
  if (side == LEFT) {
    chassis.moveToPoint(-9, 42, {.voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveToPoint(-8, 42, {.voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  }
  // toggle_loader_piston();
  // chassis.moveDistance(3, {.voltMin = 10, .exitRange = 1, .timeout = 500}).waitUntilDone();
  chassis.move(0);
  if (side == LEFT) {
    pros::delay(400);
  } else {
    pros::delay(300);
  }

  // align to goal
  if (side == LEFT) {
    chassis.moveToPoint(-25, 34, {.forwards = false, .voltMin = 10, .exitRange = 1});
  } else {
    chassis.moveToPoint(-24, 34, {.forwards = false, .voltMin = 10, .exitRange = 1});
  }
  arm.setVoltage(80);
  chassis.waitUntilDistance(10);
  arm.setIntakeDirection(OFF);
  arm.setVoltage(127);
  chassis.waitUntilDone();
  pros::delay(100);
  if (side == LEFT) {
    chassis.turnToPoint(-38, 46.5, {.exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-38, 46.5, {.voltMax = 70, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.turnToPoint(-37, 48, {.exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-37, 48, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  }
  chassis.turnToHeading(270, {.timeout = 500}).waitUntilDone();
  if (side == RIGHT) {
    // distanceResetLeft(chassis.getOdometry(), leftDistance);
  } else {
    // distanceResetRight(chassis.getOdometry(), rightDistance);
  }

  // drive back to goal
  chassis.move(-60);
  pros::delay(600);

  // score blocks in the goal
  chassis.move(-20);
  arm.score(127);
  pros::delay(600);

  if (side == RIGHT) {
    // distanceResetLeft(chassis.getOdometry(), leftDistance);
  } else {
    // distanceResetRight(chassis.getOdometry(), rightDistance);
  }

  // drive to loader
  if (side == LEFT) {
    chassis.moveToPoint(-46, 47.5, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveToPoint(-46, 48.5, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  }
  arm.setArmTargetPosition(DOWN);
  // pros::delay(100);
  if ((reduce_negative_180_to_180(chassis.getOdometry().getPose(false).theta) - (-90)) > 1)
    chassis.turnToHeading(270, {.timeout = 500}).waitUntilDone();
  toggle_loader_piston();
  pros::delay(200);

  // intake from loader
  arm.setIntakeDirection(INTAKE);
  chassis.move(60);
  pros::delay(600);
  chassis.move(15);
  if (side == LEFT) {
    pros::delay(350);
  } else {
    pros::delay(300);
  }

  if (side == RIGHT) {
    // distanceResetLeft(chassis.getOdometry(), leftDistance);
    // distanceResetFront(chassis.getOdometry(), frontDistance);
  } else {
    // distanceResetRight(chassis.getOdometry(), rightDistance);
    // distanceResetFront(chassis.getOdometry(), frontDistance);
  }

  if (side == RIGHT) {
    // move to middle
    chassis.moveDistance(-8, {.forwards = false, .voltMin = 10, .exitRange = 2}).waitUntilDone();
    // distanceResetLeft(chassis.getOdometry(), leftDistance);
    // distanceResetFront(chassis.getOdometry(), frontDistance);
    arm.setIntakeDirection(INTAKE);
    toggle_loader_piston();

    // score 4 blocks in middle goal
    chassis.turnToPoint(-16.5, 15.5).waitUntilDone();
    chassis.moveToPoint(-16.5, 15.5, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

    // score into goal
    // arm.setAutoOuttake(false);
    arm.setVoltage(50);
    arm.setIntakeDirection(OUTTAKE);
    chassis.turnToHeading(135, {.timeout = 500}).waitUntilDone();

    chassis.move(0);
    pros::delay(400);

    // arm.setVoltage(60);
    chassis.move(-10);
    pros::delay(700);

    chassis.moveToPoint(-35.5, 35.5, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.turnToHeading(270).waitUntilDone();
    toggle_wing_piston();

    // wing blocks
    chassis.move(-60);
    int i = 0;
    while (fabs(chassis.getOdometry().getPose().x) > 16) {
      pros::delay(10);
      i++;
    }
    logMessage(DEBUG, "Within 16 inches after %d ms.\n", (i * 10 + 100));
    if (side == LEFT) {
      chassis.move(0, -20);
    } else {
      chassis.move(-20, 0);
    }

    // wait until almost end of auton
    while ((overallStopwatch.get() / 1000.0) < 15) {
      pros::delay(10);
    }

    arm.setIntakeDirection(OFF);
    chassis.move(0);
  } else {
    // drive to upper center goal
    chassis.move(-30);
    pros::delay(300);
    arm.setArmTargetGoal(barc::MIDDLE_GOAL);
    chassis.moveToPoint(-14.75, 14, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1});
    pros::delay(500);
    toggle_loader_piston();
    chassis.waitUntilDone();
    chassis.move(-30);
    pros::delay(600);
    chassis.move(0);
    pros::delay(800);
    chassis.move(-20);
    pros::delay(200);
    arm.score(70);

    while ((overallStopwatch.get() / 1000.0) < 14.5) {
      pros::delay(10);
    }

    arm.setArmTargetGoal(LONG_GOAL);
    arm.score();

    // drive forward at auton end
    while ((overallStopwatch.get() / 1000.0) < 14.8) {
      pros::delay(10);
    }

    chassis.move(40);
    pros::delay(200);

    arm.setIntakeDirection(OFF);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    chassis.move(0);
  }

  chassis.move(0);
}