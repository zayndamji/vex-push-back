#include "main.h"
#include "barc/chassis.hpp"
#include "barc/log.hpp"
#include "barc/scorer.hpp"
#include "barc/test.hpp"
#include "config.hpp"
#include "pros/misc.h"
#include "pros/rtos.hpp"
#include <map>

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

  // print PIDs for debugging
  // printPIDs();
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
    // create an auton type to auton type string mapping for logging purposes
    std::map<barc::AutonType, std::string> autonTypeMap = {
        {barc::SIX_WING, "6 Wing"},
        {barc::FOUR_WING, "4 Wing"},
        {barc::FOUR_THREE, "4+3"},
        {barc::SOLO_AWP, "Solo AWP"},
        {barc::SOLO_AWP_SAFE, "Solo AWP Safe"},
        {barc::SIX_THREE, "6+3"},
        {barc::SEVEN_COUNTER, "7 Counter"},
        {barc::FOUR_THREE_COUNTER, "4+3 Counter"},
        {barc::SKILLS, "Skills"},
    };

    logMessage(INFO, "Autonomous Type: %s %s\n", ((side == LEFT) ? "Left" : "Right"),
               autonTypeMap.count(autonType) ? autonTypeMap[autonType].c_str() : "Unknown");
  }

  chassis.setMovementsEnabled(true);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);

  scorer.setScorerVoltage(127);
  scorer.setIntakeVoltage(127);

  scorer.setArmAutomaticControlEnabled(true);
  scorer.setTaskEnabled(true);

  scorer.setArmTargetPosition(DOWN);
  scorer.setArmTargetGoal(LONG_GOAL);

  scorer.setHoodOverrideEnabled(false);
  scorer.setArmPositionHoldEnabled(false);

  // testing functions (un-comment functions to test various autonomous functions)
  // test::driveSquare(chassis, chassis.getOdometry(), 96);
  // test::driveForward(chassis, chassis.getOdometry(), 36, 2, false);
  // test::turnToHeading(chassis, chassis.getOdometry());
  // test::curve(chassis, chassis.getOdometry());
  // test::curveAroundField(chassis);
  // test::distanceReset(chassis.getOdometry(), rightDistance);
  // test::exitRange(chassis);
  // test::longMovement(chassis, chassis.getOdometry());
  // test::driveDistance(chassis, chassis.getOdometry());
  // test::swingToHeading(chassis);
  // return;

  if (autonType == SIX_WING) {
    auton::six_wing();
  } else if (autonType == FOUR_WING) {
    auton::four_wing();
  } else if (autonType == FOUR_THREE) {
    auton::four_three();
  } else if (autonType == SOLO_AWP) {
    side = AutonSide::LEFT;
    auton::solo_awp();
  } else if (autonType == SOLO_AWP_SAFE) {
    auton::solo_awp_safe();
  } else if (autonType == SIX_THREE) {
    auton::six_three();
  } else if (autonType == SEVEN_COUNTER) {
    auton::seven_counter();
  } else if (autonType == FOUR_THREE_COUNTER) {
    auton::four_three_counter();
  } else if (autonType == SKILLS) {
    auton::skills();
  }

  chassis.move(0);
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

  scorer.setScorerVoltage(127);
  scorer.setIntakeVoltage(127);

  scorer.setArmAutomaticControlEnabled(true);
  scorer.setTaskEnabled(false);

  scorer.setArmTargetPosition(DOWN);

  scorer.setHoodOverrideEnabled(false);
  scorer.setArmPositionHoldEnabled(false);

  // leftDistanceOdometry.setEnabled(true);
  // rightDistanceOdometry.setEnabled(true);
  // chassis.getOdometry().setPose({-41, 0, 90}, false);

  // test::trackDistanceDriverControl(chassis, chassis.getOdometry(), controller);

  uint32_t last = pros::c::millis();
  while (true) {
    if (!scorer.getPTOEnabled()) {
      if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
        scorer.setIntakeVoltage(127);
        scorer.setIntakeDirection(INTAKE);
      } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
        scorer.setIntakeVoltage(127);
        scorer.setIntakeDirection(OUTTAKE);
      } else {
        scorer.setIntakeVoltage(127);
        scorer.setIntakeDirection(OFF);
      }
    }

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
      scorer.setPTOEnabled(true);

      hoodPiston.setValue(true);
      scorer.setArmAutomaticControlEnabled(true);
      scorer.setArmHalfScoreEnabled(true);
      scorer.setArmPositionHoldEnabled(false);
      if (scorer.getArmTargetGoal() == LONG_GOAL) {
        scorer.score(127);
      } else {
        scorer.score(60);
      }
    }

    else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
      scorer.setPTOEnabled(true);

      hoodPiston.setValue(true);
      scorer.setArmAutomaticControlEnabled(false);
      scorer.setArmHalfScoreEnabled(false);
      scorer.setArmPositionHoldEnabled(false);
      scorer.setArmTargetPosition(DOWN); // this doesn't actually do anything until the user STOPS pressing R1, but it
                                         // essentially readies the arm to go down when R1 is released

      if (autonType == SKILLS) {
        scorer.setScorerVoltage(75);
      } else {
        scorer.setScorerVoltage(127);
      }
      scorer.moveArmWithVoltage(scorer.getScorerVoltage());
    }

    else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
      scorer.setPTOEnabled(true);

      hoodPiston.setValue(true);
      scorer.setArmAutomaticControlEnabled(false);
      scorer.setArmHalfScoreEnabled(false);
      scorer.setArmPositionHoldEnabled(false);
      scorer.setArmTargetPosition(DOWN); // this doesn't actually do anything until the user STOPS pressing R1, but it
                                         // essentially readies the arm to go down when R1 is released

      if (autonType == SKILLS) {
        scorer.setScorerVoltage(40);
      } else {
        scorer.setScorerVoltage(60);
      }
      scorer.moveArmWithVoltage(scorer.getScorerVoltage());
    }

    else if (!controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
      scorer.setArmTargetPosition(DOWN);
      scorer.setScorerVoltage(127);
      scorer.setArmAutomaticControlEnabled(true);
      scorer.setArmHalfScoreEnabled(false);
      scorer.setArmPositionHoldEnabled(false);
    }

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
      ArmTargetGoal armTargetGoal = scorer.getArmTargetGoal();

      if (armTargetGoal == LONG_GOAL) {
        scorer.setArmTargetGoal(MIDDLE_GOAL);
      } else if (armTargetGoal == MIDDLE_GOAL) {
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
          scorer.moveArmWithVoltage(scorer.getScorerVoltage());
        }
      }
    }

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
      loaderPiston.toggle();
    }

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
      wingPiston.toggle();
    }

    int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int leftX = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);

    chassis.arcade(leftY, leftX);

    pros::c::task_delay_until(&last, 10);
  }
}