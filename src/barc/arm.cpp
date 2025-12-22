#include "barc/arm.hpp"
#include "api.hpp"
#include "config.hpp"
#include "pros/motors.h"

using namespace barc;

std::vector<float> armPositions = {
    0,   // DOWN
    2,   // ABOVE_DOWN
    80,  // HALF_LONG
    80,  // HALF_MIDDLE
    140, // LONG
    145  // MIDDLE
};

Arm::Arm(pros::Motor &motor, pros::Rotation &rotation) : motor(motor), rotation(rotation) {
  motor.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);

  rotation.set_data_rate(10);
  rotation.set_position(0);
}

void Arm::setGoalScorePosition(GoalScorePosition goalScorePosition) {
  this->goalScorePosition = goalScorePosition;

  if (goalScorePosition == LONG_GOAL) {
    toggle_scoring_piston(false);
  } else if (goalScorePosition == MIDDLE_GOAL) {
    toggle_scoring_piston(true);
  } else if (goalScorePosition == HALF_LONG_GOAL) {
    toggle_scoring_piston(false);
  } else if (goalScorePosition == HALF_MIDDLE_GOAL) {
    toggle_scoring_piston(true);
  }

  logMessage(DEBUG, "Set goal score position to %d\n", goalScorePosition);
}

GoalScorePosition Arm::getGoalScorePosition() { return goalScorePosition; }

void Arm::score() {
  if (goalScorePosition == LONG_GOAL) {
    setTargetPosition(LONG);
  } else if (goalScorePosition == MIDDLE_GOAL) {
    setTargetPosition(MIDDLE);
  } else if (goalScorePosition == HALF_LONG_GOAL) {
    setTargetPosition(HALF_LONG);
  } else if (goalScorePosition == HALF_MIDDLE_GOAL) {
    setTargetPosition(HALF_MIDDLE);
  }
}

void Arm::setTargetPosition(ArmPosition armPosition) {
  if (!enabled)
    return;

  logMessage(TRACE, "%d, %d, %f, %f\n", this->armPosition, armPosition, armPositions[armPosition],
             armPositions[this->armPosition]);

  this->armPosition = armPosition;

  logMessage(DEBUG, "Set arm position to %d\n", armPosition);
}

ArmPosition Arm::getTargetPosition() { return armPosition; }

double Arm::getActualRotation() { return rotation.get_position() / 100.0; }

ArmPosition Arm::getActualPosition() {
  // return the position closest to the current rotation
  double currentPosition = getActualRotation();

  for (int i = 0; i < armPositions.size(); i++) {
    if (std::abs(currentPosition - armPositions[i]) < 2.0) {
      return ArmPosition(i);
    }
  }

  // if no position is close enough, return the ArmPosition directly before the current rotation
  for (int i = armPositions.size() - 1; i >= 0; i--) {
    if (currentPosition >= armPositions[i]) {
      return ArmPosition(i);
    }
  }

  return DOWN; // default
}

void Arm::setEnabled(bool enabled) { this->enabled = enabled; }

bool Arm::getEnabled() { return enabled; }

void Arm::setTaskEnabled(bool taskEnabled) { this->taskEnabled = taskEnabled; }

bool Arm::getTaskEnabled() { return taskEnabled; }

void Arm::moveArmToPosition() {
  if (!enabled)
    return;

  double actualRotation = getActualRotation();
  if (goalScorePosition == LONG_GOAL && actualRotation > armPositions[LONG] - 3) {
    setTargetPosition(DOWN);
  } else if (goalScorePosition == MIDDLE_GOAL && actualRotation > armPositions[MIDDLE] - 3) {
    setTargetPosition(DOWN);
  } else if (goalScorePosition == HALF_LONG_GOAL && actualRotation > armPositions[HALF_LONG] - 3) {
    setTargetPosition(DOWN);
  } else if (goalScorePosition == HALF_MIDDLE_GOAL && actualRotation > armPositions[HALF_MIDDLE] - 3) {
    setTargetPosition(DOWN);
  }

  double currentPosition = rotation.get_position() / 100.0;
  double aimedPosition = armPositions[armPosition];

  double diff = currentPosition - aimedPosition;

  double diffToStartPLoop = 50.0;
  int maxVoltage = 127;
  if (armPosition == DOWN) {
    diffToStartPLoop = 70.0;
  }
  double speed = -((diff / diffToStartPLoop) * maxVoltage); // P loop

  double exitRange = 1;
  if (std::abs(diff) > exitRange) {
    motor.move(speed);
  } else {
    motor.move(0);
  }
}

void Arm::moveArmWithVoltage(std::int32_t voltage) { motor.move(voltage); }

void Arm::run() {
  if (armTask == nullptr) {
    armTask = new pros::Task{[&] {
      uint32_t last = pros::c::millis();
      while (true) {
        if (taskEnabled) {
          moveArmToPosition();
        }

        pros::c::task_delay_until(&last, 10);
      }
    }};
  }
}