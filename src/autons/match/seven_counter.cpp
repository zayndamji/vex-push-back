#include "autons.h"
#include "barc/chassis.hpp"
#include "barc/stopwatch.h"
#include "config.hpp"
#include "pros/rtos.hpp"

using namespace barc;

void auton::seven_counter() {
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
  scorer.setIntakeVoltage(127);
  chassis.moveToPoint(-37, 17.625, {.voltMin = 80, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-24, 24, {.voltMax = 80, .voltMin = 30, .exitRange = 2.5});
  chassis.waitUntilDistance(3);
  loaderPiston.setValue(true);
  chassis.waitUntilDone();
  loaderPiston.setValue(false);

  // drive to blocks under goal
  if (side == RIGHT) {
    chassis.moveToPoint(-15, 26, {.voltMax = 80, .voltMin = 40, .exitRange = 2}).waitUntilDone();
    chassis.moveToPoint(-10, 41, {.voltMax = 40, .voltMin = 10, .exitRange = 7}).waitUntilDone();
    chassis.moveToPoint(-10, 41, {.voltMax = 10, .voltMin = 10, .exitRange = 1});
  } else {
    chassis.moveToPoint(-15, 26, {.voltMax = 80, .voltMin = 40, .exitRange = 2}).waitUntilDone();
    chassis.moveToPoint(-8, 41, {.voltMax = 40, .voltMin = 10, .exitRange = 7}).waitUntilDone();
    chassis.moveToPoint(-8, 41, {.voltMax = 10, .voltMin = 10, .exitRange = 1});
  }
  chassis.waitUntilDistance(3);
  loaderPiston.setValue(true);
  chassis.waitUntilDone();
  pros::delay(200);
  loaderPiston.setValue(false);
  chassis.moveDistance(-2.5, {.forwards = false, .voltMin = 20, .exitRange = 1}).waitUntilDone();

  wingPiston.setValue(true);
  chassis.turnToHeading(260, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveDistance(-2.5, {.forwards = false, .voltMin = 20, .exitRange = 1}).waitUntilDone();

  chassis.turnToHeading(270, {.voltMin = 20, .exitRange = 1}).waitUntilDone();
  chassis.moveDistance(2.5, {.voltMin = 20, .exitRange = 1}).waitUntilDone();
  pros::delay(3000);
  wingPiston.setValue(false);
  chassis.moveDistance(20, {.voltMin = 20, .exitRange = 2}).waitUntilDone();

  chassis.turnToPoint(-38, 48, {.voltMin = 20, .exitRange = 2}).waitUntilDone();
  chassis.moveToPoint(-38, 48, {.voltMin = 20, .exitRange = 2}).waitUntilDone();
  chassis.turnToHeading(270, {.voltMin = 20, .exitRange = 2}).waitUntilDone();

  // drive back to goal
  chassis.move(-80);
  pros::delay(500);

  // score blocks in the goal
  chassis.move(-20);
  scorer.score(127);
  pros::delay(100);
  scorer.score(90);
  pros::delay(600);

  // drive to loader
  loaderPiston.setValue(true);
  if (side == LEFT) {
    chassis.moveToPoint(-55, 48.75, {.voltMax = 80, .voltMin = 35, .exitRange = 2}).waitUntilDone();
  } else {
    chassis.moveToPoint(-55, 48, {.voltMax = 80, .voltMin = 35, .exitRange = 2}).waitUntilDone();
  }

  // intake from loader
  scorer.setIntakeDirection(INTAKE);
  scorer.setIntakeVoltage(127);
  chassis.move(35);
  pros::delay(500);
  chassis.move(15);
  if (side == RIGHT) {
    pros::delay(250);
  } else {
    pros::delay(150);
  }

  if (side == RIGHT) {
    // move to middle
    chassis.moveDistance(-8, {.forwards = false, .voltMin = 10, .exitRange = 2}).waitUntilDone();
    scorer.setIntakeDirection(INTAKE);
    loaderPiston.setValue(false);

    // score 4 blocks in middle goal
    chassis.turnToPoint(-11.25, 14, {.exitRange = 2}).waitUntilDone();
    chassis.moveToPoint(-12.25, 14, {.voltMin = 40, .exitRange = 3}).waitUntilDone();
    chassis.move(20);
    pros::delay(200);
    scorer.setIntakeVoltage(60);
    scorer.setIntakeDirection(OUTTAKE);
    chassis.moveDistance(-2, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    scorer.setIntakeVoltage(70);
    pros::delay(900);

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
    chassis.turnToPoint(-14, 12.5, {.forwards = false, .voltMin = 10, .exitRange = 5, .timeout = 700}).waitUntilDone();
    chassis.moveToPoint(-14, 12.5, {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 1, .timeout = 1000})
        .waitUntilDone();

    chassis.move(-45);
    pros::delay(100);
    scorer.setHoodOverrideEnabled(true);
    hoodPiston.setValue(true);
    scorer.score(45);
    chassis.move(-15);
    pros::delay(900);
    loaderPiston.setValue(false);

    pros::delay(500);
    chassis.moveDistance(6, {.voltMin = 20, .exitRange = 2}).waitUntilDone();
    scorer.setHoodOverrideEnabled(false);
    chassis.move(-30);
    pros::delay(400);
    chassis.move(-10);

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