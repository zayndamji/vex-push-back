#include "autons.h"
#include "config.hpp"
#include "pros/rtos.hpp"
#include <sys/_intsup.h>

using namespace barc;

void auton::six_three() {
  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 + 7.125f + twoWheelOdometry.getPose().y, 0 - twoWheelOdometry.getPose().x,
                                   90 + twoWheelOdometry.getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 + 7.125f + twoWheelOdometry.getPose().y, 0 - twoWheelOdometry.getPose().x,
                                   90 + twoWheelOdometry.getPose().theta},
                                  false);
  }

  // intake 3-block cluster
  intake.setDirection(INTAKE);
  chassis.moveToPoint(-24, 22, {.voltMax = 80, .voltMin = 10, .exitRange = 16}).waitUntilDone();
  chassis.moveToPoint(-24, 22, {.voltMax = 20, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake 2 center blocks
  chassis.moveToPoint(-10, 41, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  // toggle_loader_piston();
  chassis.moveDistance(3, {.voltMin = 10, .exitRange = 1, .timeout = 500}).waitUntilDone();
  pros::delay(200);

  // align to goal
  chassis.moveToPoint(-24, 34, {.forwards = false, .voltMin = 60, .exitRange = 1}).waitUntilDone();
  // toggle_loader_piston();
  chassis.moveToPoint(-38, 47, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score 6 blocks in the goal
  chassis.move(-80);
  pros::delay(400);
  chassis.move(-40);
  pros::delay(200);
  chassis.move(-25);
  intake.setDirection(SCORE);
  pros::delay(1700);

  // drive to loader
  if (side == LEFT) {
    chassis.moveToPoint(-46, 48, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveToPoint(-46, 49, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  }
  toggle_loader_piston();
  pros::delay(100);
  chassis.turnToHeading(270, {.voltMax = 70, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);

  // intake 3 blocks from loader
  intake.setDirection(INTAKE);
  chassis.move(50);
  pros::delay(700);
  chassis.move(15);
  pros::delay(1100);

  if (side == RIGHT) {
    // drive to lower center goal
    intake.setDirection(OFF);
    chassis.moveToPoint(-24, 22, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1});
    pros::delay(500);
    toggle_loader_piston();
    chassis.waitUntilDone();

    // remove blue blocks from intake
    intake.setDirection(OUTTAKE);
    pros::delay(325);
    // intake.setFrontVoltage(60);
    intake.setDirection(INTAKE);

    // move to goal
    chassis.turnToPoint(-15, 14.5, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-15, 14.5, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    pros::delay(100);
    chassis.turnToHeading(135, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();

    // wiggle and score
    // intake.setFrontVoltage(127);
    intake.setDirection(OUTTAKE);
    pros::delay(1000);
    // for (int i = 0; i < 4; i++) {
    //   chassis.move(15, -15);
    //   pros::delay(150);
    //   chassis.move(-15, 15);
    //   pros::delay(150);
    // }

    intake.setDirection(OFF);
    chassis.move(0);
  } else {
    // drive to upper center goal
    chassis.move(-30);
    pros::delay(200);
    intake.setDirection(OFF);
    chassis.moveToPoint(-23.5, 23, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1});
    pros::delay(500);
    toggle_loader_piston();
    chassis.waitUntilDone();

    // remove blue blocks from intake
    intake.setDirection(OUTTAKE);
    pros::delay(325);
    intake.setDirection(INTAKE);

    // move to goal
    chassis.turnToPoint(-8.5, 9.75, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-8.5, 9.75, {.forwards = false, .voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    pros::delay(100);
    chassis.turnToHeading(315, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    toggle_scoring_piston();

    // score
    intake.setDirection(INTAKE);

    // turn off robot at auton end
    while ((overallStopwatch.get() / 1000.0) < 14.5) {
      pros::delay(10);
    }

    chassis.move(-30);
    pros::delay(300);
    chassis.move(30);
    pros::delay(200);

    intake.move(OFF);
    chassis.move(0);
    toggle_scoring_piston();
  }

  chassis.move(0);
}