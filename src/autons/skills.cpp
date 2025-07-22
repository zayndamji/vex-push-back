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

  // scoring positions
  Pose pos1 = {-21, 47.5, 90};
  Pose pos2 = {-21, -47.5, 90};
  Pose pos3 = {21, -47.5, 90};
  Pose pos4 = {21, 47.5, 90};
  float a = 11.75;

  // SECTION 1 - FIRST LOADER + LONG GOAL

  // move to loader
  chassis.moveToPoint(chassis.getOdometry().getPose().x, 44.75, {.voltMax = 80, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  toggle_intake_piston();
  intake.move(INTAKE);
  chassis.turnToHeading(269, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(60);
  pros::delay(1500);
  chassis.move(0);
  pros::delay(1500);

  // move back and turn
  chassis.move(-30);
  pros::delay(300);
  toggle_intake_piston();
  toggle_aligner_piston();
  chassis.turnToHeading(180, {.voltMax = 80, .voltMin = 30, .exitRange = 3}).waitUntilDone();
  chassis.turnToHeading(91, {.voltMax = 80, .voltMin = 30, .exitRange = 3}).waitUntilDone();

  // move towards goal
  chassis.moveToPoint(-40, 47.5, {.forwards = true, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(90, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks in goal
  chassis.move(30);
  pros::delay(300);
  intake.move(SCORE_LONG);
  pros::delay(3000);

  float curHeading = chassis.getOdometry().getPose(true).theta;

  chassis.getOdometry().setPose(
      {pos1.x - a * cosf(curHeading - M_PI_2), pos1.y - a * sinf(curHeading - M_PI_2), curHeading}, true);

  // SECTION 2 - SECOND LOADER + LONG GOAL

  // drive towards second loader
  chassis.moveDistance(-9, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.move(barc::OUTTAKE);
  chassis.turnToPoint(-42.5, -24, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-42.5, -24, {.voltMax = 70, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-50, -45.75, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  
  // setup for intaking from loader
  toggle_aligner_piston();
  toggle_intake_piston();
  intake.move(barc::INTAKE);
  chassis.turnToHeading(270, {.voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(60);
  pros::delay(1500);
  chassis.move(0);
  pros::delay(1500);

  // move back and turn
  chassis.move(-30);
  pros::delay(300);
  toggle_intake_piston();
  toggle_aligner_piston();
  chassis.turnToHeading(180, {.voltMax = 80, .voltMin = 30, .exitRange = 3}).waitUntilDone();
  chassis.turnToHeading(91, {.voltMax = 80, .voltMin = 30, .exitRange = 3}).waitUntilDone();

  // move towards goal
  printf("pos2: before turn: \n");
  chassis.getOdometry().printPose(false);
  chassis.moveToPoint(-40, -47.5, {.forwards = true, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(90, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  printf("pos2: after turn: \n");
  chassis.getOdometry().printPose(false);

  // score blocks in goal
  chassis.move(30);
  pros::delay(300);
  intake.move(SCORE_LONG);
  // chassis.move(10);
  pros::delay(3000);

  printf("resetting after second position\n");

  // pose reset
  chassis.getOdometry().printPose(false);
  chassis.getOdometry().printPose(true);

  curHeading = chassis.getOdometry().getPose(true).theta;

  chassis.getOdometry().setPose(
      {pos2.x - a * cosf(curHeading - M_PI_2), pos2.y - a * sinf(curHeading - M_PI_2), curHeading}, true);

  chassis.getOdometry().printPose(false);
  chassis.getOdometry().printPose(true);
  

  // SECTION 3 - THIRD LOADER + LONG GOAL

  // go to third loader
  chassis.moveDistance(-12, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.move(barc::OUTTAKE);
  chassis.turnToPoint(-36, -55, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-36, -55, {.voltMax = 80, .voltMin = 40, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(24, -59, {.voltMax = 80, .voltMin = 40, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(46.5, -47, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // setup for intaking from loader
  toggle_intake_piston();
  toggle_aligner_piston();
  intake.move(barc::INTAKE);
  chassis.turnToHeading(90, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(60);
  pros::delay(1500);
  chassis.move(0);
  pros::delay(1500);

  // move and turn to goal
  chassis.moveToPoint(37.5, -46.5, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  toggle_aligner_piston();
  chassis.turnToHeading(180, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(270, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks in goal
  chassis.move(30);
  pros::delay(300);
  intake.move(SCORE_LONG);
  // chassis.move(10);
  pros::delay(3000);

  printf("resetting after second position\n");

  // pose reset
  chassis.getOdometry().printPose(false);
  chassis.getOdometry().printPose(true);

  curHeading = chassis.getOdometry().getPose(true).theta;

  chassis.getOdometry().setPose(
      {pos3.x + a * cosf(curHeading - M_PI_2), pos3.y - a * sinf(curHeading - M_PI_2), curHeading}, true);

  chassis.getOdometry().printPose(false);
  chassis.getOdometry().printPose(true);

  return;


  // SECTION 4 - FOURTH LOADER + LONG GOAL

  // drive towards fourth loader
  chassis.moveDistance(-8, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.move(barc::OUTTAKE);
  chassis.turnToPoint(40, 24, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(40, 24, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(45, 47, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // setup for intaking from loader
  toggle_intake_piston();
  toggle_aligner_piston();
  intake.move(barc::INTAKE);
  chassis.turnToHeading(90, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(60);
  pros::delay(1500);
  chassis.move(0);
  pros::delay(1500);

  // move and turn to goal
  chassis.moveToPoint(38, 47.75, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  toggle_aligner_piston();
  chassis.turnToHeading(180, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(270, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks in goal
  chassis.move(30);
  pros::delay(300);
  intake.move(SCORE_LONG);
  // chassis.move(10);
  pros::delay(3000);

  // SECTION 5 - PARK + CLEAR OUT PARK ZONE

  // go to other side
  chassis.moveDistance(-12, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.move(barc::OUTTAKE);
  chassis.turnToPoint(36, 58, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(36, 58, {.voltMax = 80, .voltMin = 40, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-30, 58, {.voltMax = 80, .voltMin = 40, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-46.5, 48.5, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // align to park zone
  chassis.turnToPoint(-64, 24, {.forwards = true, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-64, 24, {.forwards = true, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(180, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // go into park zone and clear
  chassis.move(80);
  pros::delay(2000);
  chassis.move(0);
}