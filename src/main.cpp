#include "main.h"
#include "barc/chassis.hpp"
#include "barc/distanceReset.hpp"
#include "barc/log.hpp"
#include "barc/scorer.hpp"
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
  currentLevel = barc::DEBUG;

  logMessage(INFO, "Initialize\n");

  logMessage(INFO, "Program start.\n");

  imu.reset();
  while (imu.is_calibrating()) {
    pros::delay(50);
  }
  logMessage(INFO, "Inertial calibrated.\n");

  pros::delay(50);

  chassis.getOdometry().run();
  chassis.run();
  scorer.runTask();

  scorer.setArmTargetGoal(MIDDLE_GOAL);

  lvgl_screen_init();

  // chassis.getOdometry().setPose({-30, 48, 270}, false);

  // print PIDs for debugging
  // logMessage(DEBUG, "Lateral PID: %s\n", lateralPID.pid.toString().c_str());
  // logMessage(DEBUG, "Angular PID Short: %s\n", angularPIDShort.pid.toString().c_str());
  // logMessage(DEBUG, "Angular PID Long: %s\n", angularPIDLong.pid.toString().c_str());
  // logMessage(DEBUG, "Curve PID: %s\n", curvePID.toString().c_str());
  // logMessage(DEBUG, "Swing PID: %s\n", swingPID.toString().c_str());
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
  if (autonType == SKILLS) {
    logMessage(INFO, "Autonomous Type: Skills\n");
  } else {
    logMessage(INFO, "Autonomous Type: %s %s\n", ((side == LEFT) ? "Left" : "Right"),
               ((autonType == barc::PLACEHOLDER_1)
                    ? "X"
                    : ((autonType == barc::PLACEHOLDER_2)
                           ? "X"
                           : ((autonType == barc::SEVEN_WING)
                                  ? "7 Wing"
                                  : ((autonType == barc::FOUR_WING)
                                         ? "4 Wing"
                                         : ((autonType == barc::SIX_THREE)
                                                ? "6+3"
                                                : ((autonType == barc::SOLO_AWP) ? "Solo AWP" : "Unknown")))))));
  }

  chassis.setMovementsEnabled(true);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);

  scorer.setVoltage(127);

  scorer.setArmAutomaticControlEnabled(true);
  scorer.setTaskEnabled(true);

  scorer.setArmTargetPosition(DOWN);
  scorer.setArmTargetGoal(LONG_GOAL);

  // testing distance reset
  // chassis.getOdometry().setPose({-30, 48, 270}, false);
  // distanceResetRight(chassis.getOdometry(), rightDistance);
  // return;

  // printf("%d\n", overallStopwatch.get());
  // scorer.score();
  // return;

  // testing functions (un-comment functions to test various autonomous functions)
  // test::driveSquare(chassis, chassis.getOdometry(), 96);
  // test::driveForward(chassis, chassis.getOdometry(), 24, 3, false);
  // test::turnToHeading(chassis, chassis.getOdometry());
  // return;

  // testing exit
  // chassis.moveToPoint(0, 24, {.voltMin = 40, .exitRange = 16}).waitUntilDone();
  // chassis.moveToPoint(0, 24, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // return;

  // testing long movement
  // chassis.moveToPoint(-24, 72).waitUntilDone();
  // pros::delay(1000);
  // Pose pose = chassis.getOdometry().getPose();
  // printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);
  // chassis.moveToPoint(0, -24, {.forwards = false}).waitUntilDone();
  // pros::delay(1000);
  // pose = chassis.getOdometry().getPose();
  // printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);
  // chassis.moveToPoint(0, 0).waitUntilDone();
  // pros::delay(1000);
  // pose = chassis.getOdometry().getPose();
  // printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);

  // testing drive distance movements
  // chassis.turnToHeading(50).waitUntilDone();
  // chassis.moveDistance({.distance = 24}).waitUntilDone();
  // pros::delay(1000);
  // Pose pose = chassis.getOdometry().getPose();
  // printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);
  // chassis.turnToHeading(250).waitUntilDone();
  // chassis.moveDistance({.distance = 24}).waitUntilDone();
  // pros::delay(1000);
  // pose = chassis.getOdometry().getPose();
  // printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);

  // return;

  // scorer.setState(barc::SCORING_NEUTRAL);
  // pros::delay(700);
  // chassis.move(-127);
  // pros::delay(400);
  // chassis.move(-60);
  // while (fabs(imu.get_roll()) < 16) {
  //   pros::delay(10);
  // }
  // scorer.setState(barc::IDLE_DOWN);
  // pros::delay(200);
  // chassis.move(127);
  // pros::delay(150);
  // chassis.move(0);

  // return;

  // chassis
  //     .swingToHeading(180, {.voltMin = 10,
  //                           .exitRange = 1,
  //                           .lockedSide = barc::DriveSide::RIGHT,
  //                           .direction = barc::AngularDirection::CW_CLOCKWISE})
  //     .waitUntilDone();

  // chassis.turnToHeading(180, {.voltMin = 10, .exitRange = 1, .direction = barc::AngularDirection::CW_CLOCKWISE})
  //     .waitUntilDone();

  if (autonType == SEVEN_WING) {
    auton::seven_wing();
  } else if (autonType == FOUR_WING) {
    auton::four_wing();
  } else if (autonType == SIX_THREE) {
    auton::six_three();
  } else if (autonType == SOLO_AWP) {
    side = AutonSide::LEFT;
    auton::solo_awp();
  } else if (autonType == PLACEHOLDER_1) {
    auton::placeholder_1();
  } else if (autonType == PLACEHOLDER_2) {
    auton::placeholder_2();
  } else if (autonType == SKILLS) {
    auton::skills();
  }

  chassis.move(0);
  scorer.setIntakeDirection(OFF);
  scorer.setArmTargetPosition(DOWN);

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

  scorer.setVoltage(127);

  scorer.setArmAutomaticControlEnabled(true);
  scorer.setTaskEnabled(false);

  scorer.setArmTargetPosition(DOWN);
  scorer.setArmTargetGoal(LONG_GOAL);

  // leftDistanceOdometry.setEnabled(true);
  // rightDistanceOdometry.setEnabled(true);
  // chassis.getOdometry().setPose({-41, 0, 90}, false);

  // test::trackDistanceDriverControl(chassis, chassis.getOdometry(), controller);

  uint32_t last = pros::c::millis();
  while (true) {
    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
      scorer.setPTOEnabled(false);
      scorer.setVoltage(127);
      scorer.setIntakeDirection(INTAKE);
    } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
      scorer.setPTOEnabled(false);
      scorer.setVoltage(70);
      scorer.setIntakeDirection(OUTTAKE);
    } else {
      if (!scorer.getPTOEnabled()) {
        scorer.setVoltage(127);
        scorer.setIntakeDirection(OFF);
      }
    }

    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
      scorer.setPTOEnabled(true);

      toggle_hood_piston(true);
      scorer.setArmAutomaticControlEnabled(false);
      scorer.setArmTargetPosition(DOWN); // this doesn't actually do anything until the user STOPS pressing R1, but it
                                         // essentially readies the arm to go down when R1 is released

      if (autonType == SKILLS) {
        scorer.setVoltage(60);
      } else {
        scorer.setVoltage(127);
      }
      scorer.moveArmWithVoltage();
    }

    else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
      scorer.setPTOEnabled(true);

      toggle_hood_piston(true);
      scorer.setArmAutomaticControlEnabled(false);
      scorer.setArmTargetPosition(DOWN); // this doesn't actually do anything until the user STOPS pressing R1, but it
                                         // essentially readies the arm to go down when R1 is released

      if (autonType == SKILLS) {
        scorer.setVoltage(40);
      } else {
        scorer.setVoltage(60);
      }
      scorer.moveArmWithVoltage();
    }

    else {
      if (scorer.getPTOEnabled() && scorer.getArmActualRotation() > armPositions[ABOVE_DOWN]) {
        scorer.setVoltage(127);
        scorer.setArmAutomaticControlEnabled(true);
      }

      else if (scorer.getArmActualRotation() <= armPositions[ABOVE_DOWN]) {
        scorer.setPTOEnabled(false);
      }
    }

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
      GoalScorePosition goalScorePosition = scorer.getArmTargetGoal();

      if (goalScorePosition == LONG_GOAL) {
        scorer.setArmTargetGoal(MIDDLE_GOAL);
      } else if (goalScorePosition == MIDDLE_GOAL) {
        scorer.setArmTargetGoal(LONG_GOAL);
      }
    }

    if (!scorer.getTaskEnabled()) {
      if (!scorer.getPTOEnabled()) {
        scorer.moveIntake();
      } else {
        if (scorer.getArmAutomaticControlEnabled()) {
          scorer.moveArmToPosition();
        } else {
          scorer.moveArmWithVoltage();
        }
      }
    }

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
      toggle_loader_piston();
    }

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
      toggle_wing_piston();
    }

    int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int leftX = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);

    chassis.arcade(leftY, leftX);

    pros::c::task_delay_until(&last, 10);
  }
}