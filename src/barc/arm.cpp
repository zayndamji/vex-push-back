#include "barc/arm.hpp"
#include "api.hpp"
#include "config.hpp"
#include "pros/motors.h"

using namespace barc;

std::vector<float> armPositions = {
    0,   // DOWN
    40,  // INTAKE_STOP
    70,  // HALF_LONG
    70,  // HALF_MIDDLE
    140, // LONG
    145  // MIDDLE
};

Arm::Arm(pros::Motor &motor, pros::Rotation &rotation) : motor(motor), rotation(rotation) {
  motor.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);

  rotation.set_data_rate(10);
  rotation.set_position(0);
}

/*
ARM CONTROL
*/

void Arm::moveArmToPosition() {
  if (!armAutomaticControlEnabled)
    return;

  // step 1: check if arm should come back down

  double actualRotation = getArmActualRotation();

  if (goalScorePosition == LONG_GOAL) {
    if (halfScoreEnabled && actualRotation > armPositions[HALF_LONG] - 3) {
      setArmTargetPosition(DOWN);
    } else if (!halfScoreEnabled && actualRotation > armPositions[LONG] - 3) {
      setArmTargetPosition(DOWN);
    }
  } else if (goalScorePosition == MIDDLE_GOAL) {
    if (halfScoreEnabled && actualRotation > armPositions[HALF_MIDDLE] - 3) {
      setArmTargetGoal(LONG_GOAL);
      setArmTargetPosition(DOWN);
    } else if (!halfScoreEnabled && actualRotation > armPositions[MIDDLE] - 3) {
      setArmTargetPosition(DOWN);
    }
  }

  // step 2: bring hood up if arm is moving to score

  if (armPosition != DOWN || actualRotation > armPositions[DOWN] + 4) {
    // printf("h %d\n", overallStopwatch.get());
    toggle_hood_piston(true);
  } else {
    toggle_hood_piston(false);
  }

  // step 3: run intake if aiming for position above DOWN and is below the INTAKE_STOP position

  if (armPosition != DOWN && actualRotation < armPositions[INTAKE_STOP]) {
    setIntakeDirection(INTAKE);
  }

  /* OLD CODE

    // step 4: outtake if arm is above INTAKE_STOP position

    if (actualRotation > armPositions[INTAKE_STOP]) {
      intake.setDirection(OUTTAKE);
    } else if (actualRotation <= armPositions[INTAKE_STOP]) {
      if (autoOuttake) {
        intake.setDirection(INTAKE);
      }
    }

  */

  // step 5: bring arm to DOWN if it is stuck

  // if (armPosition != DOWN && actualRotation > armPositions[INTAKE_STOP] && intake.getVelocity() < 5) {
  //   printf("Warning, intake stuck at %lf velocity, bringing arm down from %lf deg\n", intake.getVelocity(),
  //          actualRotation);
  //   armPosition = DOWN;
  // }

  // step 6: physically move arm to target position

  double currentPosition = rotation.get_position() / 100.0;
  double aimedPosition = armPositions[armPosition];

  double speed = voltage;
  double diff = currentPosition - aimedPosition;

  if (armPosition == DOWN) {
    double diffToStartPLoop = 70.0;
    int maxVoltage = 127;
    speed = -((diff / diffToStartPLoop) * maxVoltage); // P loop
  }

  double exitRange = 1;
  if (std::abs(diff) > exitRange) {
    setVoltage(speed);
    moveArmWithVoltage();
  } else {
    setVoltage(0);
    moveArmWithVoltage();
  }
}

void Arm::moveIntake() {
  if (intakeDirection == INTAKE) {
    setVoltage(127);
    moveArmWithVoltage();
  } else if (intakeDirection == OUTTAKE) {
    setVoltage(-127);
    moveArmWithVoltage();
  } else {
    setVoltage(0);
    moveArmWithVoltage();
  }
}

void Arm::moveArmWithVoltage() { motor.move(voltage); }

void Arm::score() {
  if (goalScorePosition == LONG_GOAL)
    score(110);
  else
    score(60);
}

void Arm::score(int armVoltage) {
  if (goalScorePosition == LONG_GOAL) {
    setArmTargetPosition(halfScoreEnabled ? HALF_LONG : LONG);
    setVoltage(armVoltage);
  } else if (goalScorePosition == MIDDLE_GOAL) {
    setArmTargetPosition(halfScoreEnabled ? HALF_MIDDLE : MIDDLE);
    setVoltage(armVoltage);
  }
}

/*
CONFIGURATION
*/

void Arm::setArmTargetPosition(ArmPosition armPosition) {
  logMessage(TRACE, "%d, %d, %f, %f\n", this->armPosition, armPosition, armPositions[armPosition],
             armPositions[this->armPosition]);

  this->armPosition = armPosition;
}

ArmPosition Arm::getArmTargetPosition() { return armPosition; }

double Arm::getArmActualRotation() { return rotation.get_position() / 100.0; }

void Arm::setArmTargetGoal(GoalScorePosition goalScorePosition) {
  this->goalScorePosition = goalScorePosition;

  if (goalScorePosition == LONG_GOAL) {
    toggle_scoring_piston(true);
  } else if (goalScorePosition == MIDDLE_GOAL) {
    toggle_scoring_piston(false);
  }

  logMessage(DEBUG, "Set goal score position to %d\n", goalScorePosition);
}

GoalScorePosition Arm::getArmTargetGoal() { return goalScorePosition; }

void Arm::setArmHalfScoreEnabled(bool halfScoreEnabled) { this->halfScoreEnabled = halfScoreEnabled; }

bool Arm::getArmHalfScoreEnabled() { return halfScoreEnabled; }

void Arm::setArmAutomaticControlEnabled(bool armAutomaticControlEnabled) {
  this->armAutomaticControlEnabled = armAutomaticControlEnabled;
}

bool Arm::getArmAutomaticControlEnabled() { return armAutomaticControlEnabled; }

void Arm::setIntakeDirection(IntakeDirection direction) { this->intakeDirection = intakeDirection; }

IntakeDirection Arm::getIntakeDirection() { return this->intakeDirection; }

void Arm::setVoltage(int voltage) { this->voltage = voltage; }

int Arm::getVoltage() { return voltage; }

void Arm::setPTOEnabled(bool ptoEnabled) { this->ptoEnabled = ptoEnabled; }

bool Arm::getPTOEnabled() { return ptoEnabled; }

/*
TASK
*/

void Arm::setTaskEnabled(bool taskEnabled) { this->taskEnabled = taskEnabled; }

bool Arm::getTaskEnabled() { return taskEnabled; }

void Arm::runTask() {
  if (armTask == nullptr) {
    armTask = new pros::Task{[&] {
      uint32_t last = pros::c::millis();
      while (true) {
        if (taskEnabled) {
          if (!ptoEnabled) {
            moveIntake();
          } else {
            moveArmToPosition();
          }
        }

        pros::c::task_delay_until(&last, 10);
      }
    }};
  }
}