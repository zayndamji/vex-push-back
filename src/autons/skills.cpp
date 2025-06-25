#include "autons.h"
#include "barc/intake.hpp"
#include "config.hpp"
#include "pros/rtos.hpp"

using namespace barc;

void auton::skills() {
  chassis.getOdometry().setPose({-48 + 7.125f + chassis.getOdometry().getPose().y,
                                 48 - 6.125f - chassis.getOdometry().getPose().x,
                                 90 + chassis.getOdometry().getPose().theta},
                                false);

  // move to loader
  chassis.moveToPoint(chassis.getOdometry().getPose().x, 45.75, {.voltMax = 80, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  toggle_intake_piston();
  intake.move(INTAKE);
  chassis.turnToHeading(270, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(60);
  pros::delay(3000);
  chassis.move(0);
  pros::delay(100);

  // move and turn to goal
  chassis.moveToPoint(-34.5, 48.75, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  chassis.turnToHeading(180, {.voltMax = 80, .voltMin = 30, .exitRange = 5}).waitUntilDone();
  chassis.turnToHeading(89, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks in goal
  chassis.move(30);
  pros::delay(300);
  intake.move(SCORE_LONG);
  // chassis.move(10);
  pros::delay(3000);

  // drive towards second loader
  chassis.moveDistance(-9, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.move(barc::OUTTAKE);
  chassis.turnToPoint(-42.5, -24, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-42.5, -24, {.voltMin = 40, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-48, -43.5, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // setup for intaking from loader
  toggle_intake_piston();
  intake.move(barc::INTAKE);
  chassis.turnToHeading(270, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(60);
  pros::delay(3000);
  chassis.move(0);
  pros::delay(100);

  // move and turn to goal
  chassis.moveToPoint(-37.5, -46.5, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  chassis.turnToHeading(180, {.voltMax = 80, .voltMin = 30, .exitRange = 5}).waitUntilDone();
  chassis.turnToHeading(89, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks in goal
  chassis.move(30);
  pros::delay(300);
  intake.move(SCORE_LONG);
  // chassis.move(10);
  pros::delay(3000);

  // go to third loader
  chassis.moveDistance(-12, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.move(barc::OUTTAKE);
  chassis.turnToPoint(-36, -56, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-36, -56, {.voltMin = 40, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(24, -60, {.voltMin = 40, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(48, -47, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // setup for intaking from loader
  toggle_intake_piston();
  intake.move(barc::INTAKE);
  chassis.turnToHeading(90, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(60);
  pros::delay(3000);
  chassis.move(0);
  pros::delay(100);

  // move and turn to goal
  chassis.moveToPoint(37.5, -48, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  chassis.turnToHeading(180, {.voltMax = 80, .voltMin = 30, .exitRange = 5}).waitUntilDone();
  chassis.turnToHeading(269, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks in goal
  chassis.move(30);
  pros::delay(300);
  intake.move(SCORE_LONG);
  // chassis.move(10);
  pros::delay(3000);

  // drive towards fourth loader
  chassis.moveDistance(-9, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.move(barc::OUTTAKE);
  chassis.turnToPoint(41.5, 24, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(41.5, 24, {.voltMin = 40, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(48, 45.5, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // setup for intaking from loader
  toggle_intake_piston();
  intake.move(barc::INTAKE);
  chassis.turnToHeading(90, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(60);
  pros::delay(3000);
  chassis.move(0);
  pros::delay(100);

  // move and turn to goal
  chassis.moveToPoint(38, 47, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  chassis.turnToHeading(180, {.voltMax = 80, .voltMin = 30, .exitRange = 5}).waitUntilDone();
  chassis.turnToHeading(269, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks in goal
  chassis.move(30);
  pros::delay(300);
  intake.move(SCORE_LONG);
  // chassis.move(10);
  pros::delay(3000);
}