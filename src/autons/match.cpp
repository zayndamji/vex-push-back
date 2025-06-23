#include "autons.h"
#include "barc/intake.hpp"
#include "config.hpp"
#include "pros/rtos.hpp"

using namespace barc;

void auton::six_plus_three() {
  chassis.getOdometry().setPose({-48 + 7.125f + twoWheelOdometry.getPose().y,
                                 48 - 6.125f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                false);

  // intake 3 blocks
  intake.move(INTAKE);
  chassis.moveToPoint(-38, 16, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-25, 24, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // go to center goal
  chassis.turnToPoint(-17, 18.5, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  chassis.moveToPoint(-17, 18.5, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(135, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks
  intake.setVoltage(70);
  intake.move(SCORE_CENTER);
  chassis.move(30);
  pros::delay(200);
  chassis.move(10);
  pros::delay(1300);

  chassis.move(0);
  intake.move(OFF);
}

void auton::nine_long() {
  chassis.getOdometry().setPose({-48 + 7.125f + twoWheelOdometry.getPose().y,
                                 48 - 6.125f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                false);

  // intake 3 blocks
  intake.move(INTAKE);
  chassis.moveToPoint(-38, 16, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-25, 24, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // move towards 2 center blocks
  chassis.moveToPoint(-13.75, 28, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.swingToHeading(0, {.voltMin = 20, .exitRange = 1}).waitUntilDone();
  chassis.moveDistance(5.5, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  chassis.turnToHeading(15, {.voltMin = 10, .exitRange = 1, .timeout = 500}).waitUntilDone();

  // go to loader
  chassis.moveToPoint(-20, 24, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(-48, 46.5, {.voltMax = 60, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  toggle_intake_piston();
  chassis.moveToPoint(-48, 46.5, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  chassis.turnToHeading(268, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(70);
  pros::delay(800);
  chassis.move(0);
  pros::delay(100);

  // move and turn to goal
  chassis.moveToPoint(-37.5, 48, {.forwards = false, .voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  chassis.turnToHeading(180, {.voltMax = 60, .voltMin = 40, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(89, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);

  // score blocks in goal
  chassis.move(30);
  pros::delay(300);
  intake.move(SCORE_LONG);
  //   for (int i = 0; i < 2; i++) {
  //     chassis.move(50, -50);
  //     pros::delay(100);
  //     chassis.move(-50, 50);
  //     pros::delay(100);
  //   }
  chassis.move(10);
  pros::delay(1500);

  // stop robot (continue scoring blocks)
  chassis.move(0);

  // anti-jam
  intake.move(ANTI_JAM_LONG);
  pros::delay(300);
  intake.move(SCORE_LONG);

  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  intake.move(OFF);
}
