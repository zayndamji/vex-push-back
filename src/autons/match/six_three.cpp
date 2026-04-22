#include "autons.h"
#include "barc/scorer.hpp"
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

  // wing up
  wingPiston.setValue(true);
  scorer.setArmTargetGoal(LONG_GOAL);
  scorer.setAutoIntake(true);
  scorer.setAutoOuttake(true);

  // intake 3-block cluster
  scorer.setIntakeDirection(INTAKE);
  scorer.setIntakeVoltage(127);
  chassis.moveToPoint(-37, 17.625, {.voltMin = 80, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-24, 24, {.voltMax = 80, .voltMin = 30, .exitRange = 2.5});
  chassis.waitUntilDistance(3);
  loaderPiston.setValue(true);
  chassis.waitUntilDone();
  loaderPiston.setValue(false);

  // drive to blocks under goal
  if (side == RIGHT) {
    chassis.moveToPoint(-15.5, 26, {.voltMax = 100, .voltMin = 20, .exitRange = 2}).waitUntilDone();
    chassis.turnToPoint(-10, 41.5, {.voltMin = 10, .exitRange = 1.5}).waitUntilDone();
    chassis.moveToPoint(-10, 41.5, {.voltMax = 60, .voltMin = 20, .exitRange = 7}).waitUntilDone();
    chassis.moveToPoint(-10, 41.5, {.voltMax = 20, .voltMin = 10, .exitRange = 1});
  } else {
    chassis.moveToPoint(-15.5, 26, {.voltMax = 100, .voltMin = 20, .exitRange = 2}).waitUntilDone();
    chassis.turnToPoint(-10, 41.5, {.voltMin = 10, .exitRange = 1.5}).waitUntilDone();
    chassis.moveToPoint(-10, 41.5, {.voltMax = 60, .voltMin = 20, .exitRange = 7}).waitUntilDone();
    chassis.moveToPoint(-10, 41.5, {.voltMax = 20, .voltMin = 10, .exitRange = 1});
  }
  chassis.waitUntilDistance(3);
  loaderPiston.setValue(true);
  chassis.waitUntilDone();
  // pros::delay(300);

  // drive back and drive forward to get block
  chassis.moveDistance(-7, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  loaderPiston.setValue(false);
  chassis.moveDistance(6, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // drive to goal
  chassis.moveDistance(-11, {.forwards = false, .voltMin = 20, .exitRange = 3}).waitUntilDone();
  if (side == RIGHT) {
    chassis.moveToPoint(-37, 47.5, {.forwards = false, .voltMax = 70, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveToPoint(-37, 46.75, {.forwards = false, .voltMax = 70, .exitRange = 1}).waitUntilDone();
  }
  pros::delay(100);
  chassis.turnToHeading(270, {.timeout = 500}).waitUntilDone();

  // drive back to goal
  chassis.move(-60);
  pros::delay(500);
  chassis.move(-127);
  pros::delay(100);
  chassis.move(-20);
  pros::delay(100);
  chassis.move(0);
  scorer.score(127);
  pros::delay(150);
  scorer.score(90);
  pros::delay(550);

  // drive to loader
  scorer.setArmTargetPosition(DOWN); // just in case
  loaderPiston.setValue(true);
  if (side == LEFT) {
    chassis.moveToPoint(-55.5, 48.75, {.voltMax = 80, .voltMin = 40, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveToPoint(-55, 48, {.voltMax = 80, .voltMin = 45, .exitRange = 1}).waitUntilDone();
  }

  // intake from loader
  scorer.setIntakeDirection(INTAKE);
  scorer.setIntakeVoltage(127);
  chassis.move(45);
  pros::delay(500);
  chassis.move(15);
  if (side == RIGHT) {
    pros::delay(250);
  } else {
    pros::delay(250);
  }

  if (side == RIGHT) {
    // move to middle
    chassis.moveDistance(-8, {.forwards = false, .voltMin = 10, .exitRange = 2}).waitUntilDone();
    scorer.setIntakeDirection(INTAKE);
    scorer.setIntakeVoltage(127);
    loaderPiston.setValue(false);

    // score into low goal
    chassis.turnToPoint(-13, 15.5, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-13, 15.5, {.voltMin = 20, .exitRange = 3}).waitUntilDone();
    chassis.move(20);
    pros::delay(400);
    scorer.setAutoOuttake(false);
    scorer.setAutoIntake(false);
    chassis.move(-10);
    pros::delay(150);
    scorer.setIntakeVoltage(40);
    scorer.setIntakeDirection(OUTTAKE);
    pros::delay(700);
    chassis.move(0);
    pros::delay(250);

    if (wingConfig == ENABLED) {
      chassis.moveToPoint(-34, 37, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
      chassis.turnToHeading(270, {.exitRange = 1}).waitUntilDone();
      scorer.setIntakeDirection(OUTTAKE);
      scorer.setIntakeVoltage(127);
      wingPiston.setValue(false);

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
    }

    // wait until almost end of auton
    while ((overallStopwatch.get() / 1000.0) < 15) {
      pros::delay(10);
    }

    scorer.setIntakeDirection(OFF);
    chassis.move(0);
  } else {
    // drive to upper center goal
    chassis.move(-30);
    pros::delay(300);
    scorer.setIntakeDirection(INTAKE);
    scorer.setIntakeVoltage(127);
    scorer.setArmTargetGoal(barc::MIDDLE_GOAL);
    chassis.turnToPoint(-14, 13.5, {.forwards = false, .voltMin = 10, .exitRange = 5, .timeout = 700}).waitUntilDone();
    chassis.moveToPoint(-14, 13.5, {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 1, .timeout = 1000})
        .waitUntilDone();

    chassis.move(-45);
    pros::delay(200);
    chassis.move(-15);
    pros::delay(100);

    scorer.setHoodOverrideEnabled(true);
    hoodPiston.setValue(true);
    scorer.score(45);
    pros::delay(900);
    loaderPiston.setValue(false);

    if (wingConfig == ENABLED) {
      chassis.moveToPoint(-30, 36.75, {.voltMax = 100, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
      scorer.setHoodOverrideEnabled(false);
      chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
      scorer.setArmTargetPosition(DOWN); // just in case
      scorer.setAutoIntake(false);
      scorer.setAutoOuttake(false);
      scorer.setIntakeDirection(OUTTAKE);
      scorer.setIntakeVoltage(127);
      wingPiston.setValue(false);

      // wing blocks
      chassis.move(-60);
      int i = 0;
      while (fabs(chassis.getOdometry().getPose().x) > 16) {
        pros::delay(10);
        i++;
      }
      logMessage(DEBUG, "Within 16 inches after %d ms.\n", (i * 10 + 100));
      logMessage(DEBUG, "Overall time: %.3lf seconds.\n", (overallStopwatch.get() / 1000.0));
      if (side == LEFT) {
        chassis.move(0, -20);
      } else {
        chassis.move(-20, 0);
      }
    } else {
      pros::delay(500);
      chassis.moveDistance(6, {.voltMin = 20, .exitRange = 2}).waitUntilDone();
      scorer.setHoodOverrideEnabled(false);
      scorer.setArmTargetPosition(DOWN); // just in case
      scorer.setAutoIntake(false);
      scorer.setAutoOuttake(false);
      scorer.setIntakeDirection(OUTTAKE);
      scorer.setIntakeVoltage(127);

      chassis.move(-30);
      pros::delay(400);
      chassis.move(-10);
    }

    // drive forward at auton end
    while ((overallStopwatch.get() / 1000.0) < 15) {
      pros::delay(10);
    }

    scorer.setIntakeDirection(OFF);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    chassis.move(0);
  }

  chassis.move(0);
}