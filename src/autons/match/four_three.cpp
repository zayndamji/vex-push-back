#include "autons.h"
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
  if (side == RIGHT) {
    chassis.moveToPoint(chassis.getOdometry().getPose().x, 43.75, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
        .waitUntilDone();
  } else {
    chassis.moveToPoint(chassis.getOdometry().getPose().x, 43.75, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
        .waitUntilDone();
  }
  loaderPiston.setValue(true);
  scorer.setIntakeDirection(INTAKE);
  chassis.turnToHeading(270, {.exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(45);
  pros::delay(700);
  chassis.move(15);
  if (side == RIGHT) {
    pros::delay(375);
  } else {
    pros::delay(300);
  }

  // drive back to goal
  PID curvePIDGoal{1.0, 0, 10};
  if (side == RIGHT) {
    chassis
        .moveToPoint(-34, 48,
                     {.forwards = false, .voltMin = 40, .exitRange = 2, .timeout = 1000, .curvePID = &curvePIDGoal})
        .waitUntilDone();
  } else {
    chassis
        .moveToPoint(-34, 48.5,
                     {.forwards = false, .voltMin = 40, .exitRange = 2, .timeout = 1000, .curvePID = &curvePIDGoal})
        .waitUntilDone();
  }
  if ((reduce_negative_180_to_180(chassis.getOdometry().getPose(false).theta) - (-90)) > 1)
    chassis.turnToHeading(270, {.timeout = 500}).waitUntilDone();

  // score blocks in the goal
  chassis.move(-60);
  pros::delay(400);
  chassis.move(0);
  pros::delay(200);
  // pros::delay(500); // qual only
  chassis.move(-15);
  scorer.score(90);
  // scorer.score(90); // qual only
  pros::delay(600);
  loaderPiston.setValue(false);

  if (side == RIGHT) {
    // intake 3-block cluster
    chassis.turnToPoint(-24.5, 25, {.exitRange = 3, .timeout = 800}).waitUntilDone();
    scorer.setIntakeDirection(INTAKE);
    chassis.moveToPoint(-24.5, 25, {.voltMax = 90, .voltMin = 40, .exitRange = 12}).waitUntilDone();
    loaderPiston.setValue(true);
    chassis.moveToPoint(-24.5, 25, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    loaderPiston.setValue(false);

    // score into goal
    chassis.turnToPoint(-15, 14, {.exitRange = 3}).waitUntilDone();
    chassis.moveToPoint(-15, 14, {.voltMin = 40, .exitRange = 3}).waitUntilDone();
    scorer.setScorerVoltage(22);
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
    // intake 3-block cluster
    chassis.moveDistance(7, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.turnToPoint(-25.25, 25, {.exitRange = 3, .timeout = 800}).waitUntilDone();
    scorer.setIntakeDirection(INTAKE);
    chassis.moveToPoint(-25.25, 25, {.voltMax = 90, .voltMin = 40, .exitRange = 13}).waitUntilDone();
    loaderPiston.setValue(true);
    chassis.moveToPoint(-25.25, 25, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    // pros::delay(500); // quals only

    // drive to upper center goal
    scorer.setArmTargetGoal(barc::MIDDLE_GOAL);
    chassis.turnToPoint(-15, 13, {.forwards = false, .voltMin = 10, .exitRange = 5, .timeout = 700}).waitUntilDone();
    chassis.moveToPoint(-15, 13, {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
    chassis.move(-10);
    // pros::delay(1200); // quals only
    pros::delay(500);
    chassis.move(-40);
    scorer.score(70);
    pros::delay(100);
    scorer.score(45);
    pros::delay(100);
    chassis.move(-15);
    pros::delay(800);
    loaderPiston.setValue(false);

    // // quals only
    // while ((overallStopwatch.get() / 1000.0) < 14.7) {
    //   pros::delay(10);
    // }

    // // quals only
    // scorer.score();
    // pros::delay(100);
    // chassis.move(80);
    // pros::delay(200);
    // chassis.move(0);

    // return; // quals only

    chassis.moveToPoint(-30, 37.5, {.voltMax = 100, .voltMin = 10, .exitRange = 1}).waitUntilDone();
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
  }

  chassis.move(0);
}