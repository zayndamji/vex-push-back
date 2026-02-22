#include "barc/scorer.hpp"
#include "api.hpp"
#include "config.hpp"
#include "pros/adi.hpp"
#include "pros/motors.h"

using namespace barc;

std::vector<float> armPositions = {
    0,   // DOWN
    4,   // ABOVE_DOWN
    70,  // HALF_LONG
    70,  // HALF_MIDDLE
    140, // LONG
    145  // MIDDLE
};

Scorer::Scorer(pros::Motor &motor, pros::Rotation &rotation, pros::adi::Pneumatics &pto)
    : motor(motor), rotation(rotation), pto(pto) {
  motor.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);

  rotation.set_data_rate(10);
  rotation.set_position(0);
}

/*
ARM CONTROL
*/

void Scorer::moveArmToPosition() {
  if (!armAutomaticControlEnabled || !ptoEnabled)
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
      setArmTargetPosition(DOWN);
    } else if (!halfScoreEnabled && actualRotation > armPositions[MIDDLE] - 3) {
      setArmTargetPosition(DOWN);
    }
  }

  // step 2: bring hood up if arm is moving to score

  if (armPosition != DOWN || actualRotation > armPositions[ABOVE_DOWN]) {
    toggle_hood_piston(true);
  } else {
    toggle_hood_piston(false);
  }

  // step 3: physically move arm to target position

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

void Scorer::moveIntake() {
  if (ptoEnabled)
    return;

  toggle_hood_piston(false);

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

void Scorer::moveArmWithVoltage() { motor.move(voltage); }

void Scorer::score() {
  if (goalScorePosition == LONG_GOAL)
    score(110);
  else
    score(60);
}

void Scorer::score(int armVoltage) {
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

void Scorer::setArmTargetPosition(ArmPosition armPosition) {
  logMessage(TRACE, "%d, %d, %f, %f\n", this->armPosition, armPosition, armPositions[armPosition],
             armPositions[this->armPosition]);

  this->armPosition = armPosition;
}

ArmPosition Scorer::getArmTargetPosition() { return armPosition; }

double Scorer::getArmActualRotation() { return rotation.get_position() / 100.0; }

void Scorer::setArmTargetGoal(GoalScorePosition goalScorePosition) {
  this->goalScorePosition = goalScorePosition;

  if (goalScorePosition == LONG_GOAL) {
    toggle_scoring_piston(true);
  } else if (goalScorePosition == MIDDLE_GOAL) {
    toggle_scoring_piston(false);
  }

  logMessage(DEBUG, "Set goal score position to %d\n", goalScorePosition);
}

GoalScorePosition Scorer::getArmTargetGoal() { return goalScorePosition; }

void Scorer::setArmHalfScoreEnabled(bool halfScoreEnabled) { this->halfScoreEnabled = halfScoreEnabled; }

bool Scorer::getArmHalfScoreEnabled() { return halfScoreEnabled; }

void Scorer::setArmAutomaticControlEnabled(bool armAutomaticControlEnabled) {
  this->armAutomaticControlEnabled = armAutomaticControlEnabled;
}

bool Scorer::getArmAutomaticControlEnabled() { return armAutomaticControlEnabled; }

void Scorer::setIntakeDirection(IntakeDirection intakeDirection) { this->intakeDirection = intakeDirection; }

IntakeDirection Scorer::getIntakeDirection() { return this->intakeDirection; }

void Scorer::setVoltage(int voltage) { this->voltage = voltage; }

int Scorer::getVoltage() { return voltage; }

void Scorer::setPTOEnabled(bool ptoEnabled) {
  pto.set_value(ptoEnabled);
  this->ptoEnabled = ptoEnabled;
}

bool Scorer::getPTOEnabled() { return ptoEnabled; }

/*
TASK
*/

void Scorer::setTaskEnabled(bool taskEnabled) { this->taskEnabled = taskEnabled; }

bool Scorer::getTaskEnabled() { return taskEnabled; }

void Scorer::runTask() {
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