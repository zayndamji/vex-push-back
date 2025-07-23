#include "autons.h"
#include "barc/intake.hpp"
#include "barc/util.hpp"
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
  chassis.moveToPoint(chassis.getOdometry().getPose().x, 45.25, {.voltMax = 60, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  toggle_intake_piston();
  intake.move(INTAKE);
  chassis.turnToHeading(271, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(60);
  pros::delay(1200);
  chassis.move(0);
  pros::delay(1800);

  // move back and turn
  chassis.move(-30);
  pros::delay(300);
  toggle_intake_piston();
  toggle_aligner_piston();
  chassis.turnToHeading(180, {.voltMax = 80, .voltMin = 30, .exitRange = 3}).waitUntilDone();
  chassis.turnToHeading(91, {.voltMax = 80, .voltMin = 30, .exitRange = 3}).waitUntilDone();

  // move towards goal
  chassis.moveToPoint(-40, 48, {.forwards = true, .voltMax = 30, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(91, {.voltMax = 30, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks in goal
  chassis.move(30);
  pros::delay(300);
  intake.move(SCORE_LONG);
  pros::delay(3000);

  float curHeading = chassis.getOdometry().getPose(true).theta;

  chassis.getOdometry().setPose(
      {pos1.x - a * cosf(curHeading - M_PI_2), pos1.y + a * sinf(curHeading - M_PI_2), curHeading}, true);
  
  // SECTION 2 - SECOND LOADER + LONG GOAL

  // drive towards second loader
  chassis.moveDistance(-9, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.move(barc::OUTTAKE);
  chassis.turnToPoint(-42.5, -24, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-42.5, -24, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-50, -46, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  
  // setup for intaking from loader
  toggle_aligner_piston();
  toggle_intake_piston();
  intake.move(barc::INTAKE);
  chassis.turnToHeading(270, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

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
  chassis.moveToPoint(-40, -48, {.forwards = true, .voltMax = 35, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(90, {.voltMax = 35, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks in goal
  chassis.move(30);
  pros::delay(300);
  intake.move(SCORE_LONG);
  pros::delay(3000);

  // pose reset
  curHeading = chassis.getOdometry().getPose(true).theta;

  chassis.getOdometry().setPose(
      {pos2.x - a * cosf(curHeading - M_PI_2), pos2.y + a * sinf(curHeading - M_PI_2), curHeading}, true);

  printf("pos2 reset: \n");
  chassis.getOdometry().printPose(false);

  // SECTION 3 - THIRD LOADER + LONG GOAL

  // go to third loader
  chassis.moveDistance(-12, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.move(barc::OUTTAKE);
  chassis.turnToPoint(-36, -57, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-36, -57, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(24, -61, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(38, -52, {.voltMax = 30, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(41, -49, {.voltMax = 30, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(90, {.voltMax = 30, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  toggle_aligner_piston();
  chassis.moveToPoint(50, -47.5, {.voltMax = 30, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  printf("pos3 ready to turn to loader: \n");
  chassis.getOdometry().printPose(false);

  // setup for intaking from loader
  intake.move(barc::INTAKE);
  chassis.turnToHeading(90, {.voltMax = 30, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  printf("pos3 at loader: \n");
  chassis.getOdometry().printPose(false);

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
  chassis.turnToHeading(180, {.voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(270, {.voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  
  // move and turn to goal
  chassis.moveToPoint(37.5, -48.5, {.forwards = true, .voltMax = 35, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(270, {.voltMax = 35, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  printf("pos3 aitming at goal: \n");
  chassis.getOdometry().printPose(false); 


  // score blocks in goal
  chassis.move(30);
  pros::delay(300);
  intake.move(SCORE_LONG);
  pros::delay(3000);

  printf("resetting after third position\n");

  curHeading = chassis.getOdometry().getPose(true).theta;

  curHeading = barc::sanitizeAngle(chassis.getOdometry().getPose(true).theta, true);
  chassis.getOdometry().setPose(
      {pos3.x - a * cosf(curHeading - M_PI_2), pos3.y + a * sinf(curHeading - M_PI_2), curHeading}, true);
  chassis.getOdometry().printPose(false);

  // SECTION 4 - FOURTH LOADER + LONG GOAL

  // drive towards fourth loader
  chassis.moveDistance(-8, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.move(barc::OUTTAKE);
  chassis.turnToPoint(40, 24, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(40, 24, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(45, 46, {.voltMax = 35, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // setup for intaking from loader
  toggle_intake_piston();
  toggle_aligner_piston();
  intake.move(barc::INTAKE);
  chassis.turnToHeading(90, {.voltMax = 35, .voltMin = 10, .exitRange = 1}).waitUntilDone();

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
  chassis.turnToHeading(180, {.voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(270, {.voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // move and turn to goal
  chassis.moveToPoint(38, 47, {.forwards = true, .voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(270, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.getOdometry().printPose(false);

  // score blocks in goal
  chassis.move(30);
  pros::delay(300);
  intake.move(SCORE_LONG);
  pros::delay(3000);

  printf("resetting after fourth position\n");

  curHeading = chassis.getOdometry().getPose(true).theta;

  curHeading = barc::sanitizeAngle(chassis.getOdometry().getPose(true).theta, true);
  chassis.getOdometry().setPose(
      {pos4.x - a * cosf(curHeading - M_PI_2), pos4.y + a * sinf(curHeading - M_PI_2), curHeading}, true);
  chassis.getOdometry().printPose(false);

  // SECTION 5 - PARK + CLEAR OUT PARK ZONE

  // go to other side
  chassis.moveDistance(-12, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.move(barc::OUTTAKE);
  chassis.turnToPoint(36, 57, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(36, 57, {.voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-38, 57, {.voltMax = 80, .voltMin = 40, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-46.5, 48.5, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();


  // align to park zone
  chassis.turnToPoint(-63, 24, {.forwards = true, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-63, 24, {.forwards = true, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(180, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // go into park zone and clear
  chassis.move(80);
  pros::delay(2000);
  chassis.move(0);
}