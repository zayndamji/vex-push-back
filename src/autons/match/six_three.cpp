#include "autons.h"
#include "barc/distanceReset.hpp"
#include "barc/scorer.hpp"
#include "barc/util.hpp"
#include "config.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include <sys/_intsup.h>

using namespace barc;

void auton::six_three() {
  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 - 7.25f + chassis.getOdometry().getPose().y,
                                   24 - 6.375f - chassis.getOdometry().getPose().x,
                                   90 + chassis.getOdometry().getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 - 7.25f + chassis.getOdometry().getPose().y,
                                   -24 + 6.375f - chassis.getOdometry().getPose().x,
                                   90 + chassis.getOdometry().getPose().theta},
                                  false);
  }

  scorer.setArmTargetGoal(LONG_GOAL);
  wingPiston.setValue(true);

  // intake 3-block cluster
  scorer.setIntakeDirection(INTAKE);
  chassis.moveToPoint(-36, 17.625, {.voltMin = 80, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-24, 24, {.voltMax = 80, .voltMin = 10, .exitRange = 1});
  chassis.waitUntilDistance(3);
  loaderPiston.setValue(true);
  chassis.waitUntilDone();
  loaderPiston.setValue(false);

  // drive to loader
  chassis.turnToPoint(-39, 48.5, {.exitRange = 3}).waitUntilDone();
  chassis.moveToPoint(-39, 48.5, {.voltMin = 10, .exitRange = 2}).waitUntilDone();
  pros::delay(100);
  chassis.turnToHeading(272, {.exitRange = 3, .timeout = 800}).waitUntilDone();
  if (side == RIGHT) {
    // distanceResetLeft(chassis.getOdometry(), leftDistance);
  } else {
    // distanceResetRight(chassis.getOdometry(), rightDistance);
  }

  // drive back to goal
  chassis.move(-60);
  pros::delay(300);

  // score blocks in the goal
  chassis.move(-20);
  scorer.score(90);
  pros::delay(600);

  if (side == RIGHT) {
    // distanceResetLeft(chassis.getOdometry(), leftDistance);
  } else {
    // distanceResetRight(chassis.getOdometry(), rightDistance);
  }

  // drive to loader
  loaderPiston.setValue(true);
  chassis.moveToPoint(-48, 47.75, {.voltMin = 40, .exitRange = 3}).waitUntilDone();
  scorer.setIntakeDirection(INTAKE);

  // intake from loader
  chassis.move(40);
  pros::delay(600);
  chassis.move(15);
  if (side == LEFT) {
    pros::delay(350);
  } else {
    pros::delay(400);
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
    scorer.setIntakeDirection(INTAKE);
    loaderPiston.setValue(false);

    // score 4 blocks in middle goal
    chassis.turnToPoint(-13, 14).waitUntilDone();
    chassis.moveToPoint(-13, 14, {.voltMin = 30, .exitRange = 1}).waitUntilDone();
    chassis.move(30);
    pros::delay(300);

    // score into goal
    // scorer.setAutoOuttake(false);
    scorer.setVoltage(40);
    scorer.setIntakeDirection(OUTTAKE);
    pros::delay(500);

    // scorer.setVoltage(60);
    chassis.move(-10);
    pros::delay(700);

    chassis.moveToPoint(-35.5, 37, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.turnToHeading(270).waitUntilDone();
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
    scorer.setArmTargetGoal(barc::MIDDLE_GOAL);
    chassis.moveToPoint(-14.75, 14, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1});
    pros::delay(500);
    loaderPiston.setValue(false);
    chassis.waitUntilDone();
    chassis.move(-30);
    pros::delay(600);
    chassis.move(0);
    pros::delay(800);
    chassis.move(-20);
    pros::delay(200);
    scorer.score(70);

    while ((overallStopwatch.get() / 1000.0) < 14.5) {
      pros::delay(10);
    }

    scorer.setArmTargetGoal(LONG_GOAL);
    scorer.score();

    // drive forward at auton end
    while ((overallStopwatch.get() / 1000.0) < 14.8) {
      pros::delay(10);
    }

    chassis.move(40);
    pros::delay(200);

    scorer.setIntakeDirection(OFF);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    chassis.move(0);
  }

  chassis.move(0);
}