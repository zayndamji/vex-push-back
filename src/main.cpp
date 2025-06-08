#include "main.h"
#include "barc/intake.hpp"
#include "barc/log.hpp"
#include "barc/test.hpp"
#include "config.hpp"
#include "pros/misc.h"
#include "pros/rtos.hpp"

Stopwatch overallStopwatch{"general"};

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
  logMessage(barc::INFO, "Initialize\n");

  logMessage(INFO, "Program start.\n");

  imu.reset();
  while (imu.is_calibrating()) {
    pros::delay(50);
  }
  logMessage(INFO, "Inertial calibrated.\n");

  pros::delay(50);

  twoWheelOdometry.run();
  chassis.run();

  lvgl_screen_init();

  currentLevel = barc::DEBUG;
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() { logMessage(barc::INFO, "Disabled\n"); }

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() { logMessage(barc::INFO, "Competition initialize\n"); }

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() {
  logMessage(barc::INFO, "Autonomous\n");

  print_to_controller = false;

  overallStopwatch.reset();

  logMessage(INFO, "Battery Level: %.0lf%%\n", pros::battery::get_capacity());

  if (matchType != SKILLS) {
    logMessage(INFO, "Autonomous Type: %s %s %s %s\n", ((color == RED) ? "Red" : "Blue"),
               ((autonType == AWP) ? "AWP" : ((autonType == NEGATIVE) ? "Negative" : "Positive")),
               ((matchType == QUALS) ? "Quals" : "Elims"), ((riskLevel == SAFE) ? "Safe" : "Rush"));
  } else {
    logMessage(INFO, "Autonomous Type: Skills\n");
  }

  chassis.setMovementsEnabled(true);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);

  chassis.moveToPoint(24, 24, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.moveToPoint(0, 0, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  return;

  // if (matchType == SKILLS) {
  //   lateralPID = {12, 0, 44};
  // }

  // testing drive around field
  // chassis.moveToPoint(0, 96, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  // chassis.turnToPoint(96, 96, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  // chassis.moveToPoint(96, 96, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  // chassis.turnToPoint(96, 0, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  // chassis.moveToPoint(96, 0, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  // chassis.turnToPoint(0, 0, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  // chassis.moveToPoint(0, 0, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  // chassis.turnToHeading(0, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  // pros::delay(1000);
  // printf("%lf, %lf, %lf\n", twoWheelOdometry.getPose().x, twoWheelOdometry.getPose().y,
  //        twoWheelOdometry.getPose().theta);
  // return;

  // testing basic movement
  // for (int i = 0; i < 2; i++) {
  //   chassis.moveDistance(24, {.voltMin = 10, .exitRange = 1, .angularCorrection = false})
  //       .waitUntilDone();
  //   chassis.move(0);
  //   pros::delay(1000);
  //   Pose pose = twoWheelOdometry.getPose();
  //   printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);
  // }
  // chassis.turnToHeading(180).waitUntilDone();
  // return;

  // testing turn to heading
  // chassis.turnToHeading(90, {.exitRange = 0.5}).waitUntilDone();
  // pros::delay(1000);
  // Pose pose = twoWheelOdometry.getPose();
  // printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);
  // chassis.turnToHeading(225, {.exitRange = 0.5}).waitUntilDone();
  // pros::delay(1000);
  // pose = twoWheelOdometry.getPose();
  // printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);
  // chassis.turnToHeading(315, {.exitRange = 0.5}).waitUntilDone();
  // pros::delay(1000);
  // pose = twoWheelOdometry.getPose();
  // printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);
  // chassis.turnToHeading(0, {.exitRange = 0.5}).waitUntilDone();
  // pros::delay(1000);
  // pose = twoWheelOdometry.getPose();
  // printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);
  // return;

  // testing basic turns
  // chassis.turnToPoint(24, 24).waitUntilDone();
  // chassis.move(0);
  // pros::delay(1000);
  // Pose pose = twoWheelOdometry.getPose();
  // printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);
  // chassis.turnToPoint(-24, 24).waitUntilDone();
  // chassis.move(0);
  // pros::delay(1000);
  // pose = twoWheelOdometry.getPose();
  // printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);
  // chassis.turnToHeading(45).waitUntilDone();
  // chassis.move(0);
  // pros::delay(1000);
  // Pose pose = twoWheelOdometry.getPose();
  // printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);

  // testing long movement
  // chassis.moveToPoint(-24, 72).waitUntilDone();
  // pros::delay(1000);
  // Pose pose = twoWheelOdometry.getPose();
  // printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);
  // chassis.moveToPoint(0, -24, {.forwards = false}).waitUntilDone();
  // pros::delay(1000);
  // pose = twoWheelOdometry.getPose();
  // printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);
  // chassis.moveToPoint(0, 0).waitUntilDone();
  // pros::delay(1000);
  // pose = twoWheelOdometry.getPose();
  // printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);

  // testing drive distance movements
  // chassis.turnToHeading(50).waitUntilDone();
  // chassis.moveDistance({.distance = 24}).waitUntilDone();
  // pros::delay(1000);
  // Pose pose = twoWheelOdometry.getPose();
  // printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);
  // chassis.turnToHeading(250).waitUntilDone();
  // chassis.moveDistance({.distance = 24}).waitUntilDone();
  // pros::delay(1000);
  // pose = twoWheelOdometry.getPose();
  // printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);

  // return;

  // arm.setState(barc::SCORING_NEUTRAL);
  // pros::delay(700);
  // chassis.move(-127);
  // pros::delay(400);
  // chassis.move(-60);
  // while (fabs(imu.get_roll()) < 16) {
  //   pros::delay(10);
  // }
  // arm.setState(barc::IDLE_DOWN);
  // pros::delay(200);
  // chassis.move(127);
  // pros::delay(150);
  // chassis.move(0);

  // return;

  logMessage(INFO, "Autonomous Duration: %.3lf seconds.\n", (overallStopwatch.get() / 1000.0));
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol() {
  logMessage(barc::INFO, "Driver control\n");

  // autonomous();
  // pros::delay(100000);

  print_to_controller = false;

  chassis.setMovementsEnabled(false);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

  // leftDistanceOdometry.setEnabled(true);
  // rightDistanceOdometry.setEnabled(true);
  // twoWheelOdometry.setPose({-41, 0, 90}, false);

  // trackDistanceDriverControl(chassis, twoWheelOdometry, controller);

  uint32_t last = pros::c::millis();
  while (true) {
    int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int leftX = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);

    chassis.arcade(leftY, leftX);

    pros::c::task_delay_until(&last, 10);
  }
}