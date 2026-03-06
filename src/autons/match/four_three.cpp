#include "autons.h"
#include "barc/distanceReset.hpp"
#include "barc/scorer.hpp"
#include "barc/util.hpp"
#include "config.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include <sys/_intsup.h>

using namespace barc;

void auton::four_three() {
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

  // wing up
  wingPiston.setValue(true);
  scorer.setArmTargetGoal(LONG_GOAL);

  // move to loader
  chassis.moveToPoint(chassis.getOdometry().getPose().x, 43.75, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  loaderPiston.setValue(true);
  scorer.setIntakeDirection(INTAKE);
  chassis.turnToHeading(270, {.exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(45);
  pros::delay(700);
  chassis.move(15);
  pros::delay(375);

  // drive back to goal
  chassis.moveToPoint(-34, 48, {.forwards = false, .voltMin = 40, .exitRange = 4, .timeout = 1000}).waitUntilDone();
  if ((reduce_negative_180_to_180(chassis.getOdometry().getPose(false).theta) - (-90)) > 1)
    chassis.turnToHeading(270, {.timeout = 500}).waitUntilDone();

  // score blocks in the goal
  chassis.move(-40);
  pros::delay(300);
  chassis.move(0);
  pros::delay(300);
  chassis.move(-15);
  scorer.score(78);
  pros::delay(600);
  loaderPiston.setValue(false);

  // intake 3-block cluster
  chassis.turnToPoint(-24.5, 25, {.exitRange = 3, .timeout = 800}).waitUntilDone();
  scorer.setIntakeDirection(INTAKE);
  chassis.moveToPoint(-24.5, 25, {.voltMax = 90, .voltMin = 40, .exitRange = 12}).waitUntilDone();
  loaderPiston.setValue(true);
  chassis.moveToPoint(-24.5, 25, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  loaderPiston.setValue(false);

  if (side == RIGHT) {
    // score into goal
    chassis.turnToPoint(-15, 14, {.exitRange = 3}).waitUntilDone();
    chassis.moveToPoint(-15, 14, {.voltMin = 40, .exitRange = 3}).waitUntilDone();
    scorer.setVoltage(22);
    scorer.setIntakeDirection(OUTTAKE);
    chassis.move(40);
    pros::delay(600);

    chassis.moveToPoint(-34, 36.5, {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.turnToHeading(270, {.exitRange = 1}).waitUntilDone();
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