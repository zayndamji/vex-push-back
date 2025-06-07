#include "barc/arm.hpp"
#include "autons.h"
#include "barc/intake.hpp"
#include "barc/log.hpp"
#include "config.hpp"
#include "pros/motors.h"

using namespace barc;

float armPosition[] = {
    2,   // IDLE_DOWN
    25,  // LOADING
    24,  // LOADING_FROM_TOP
    153, // SCORING_NEUTRAL
    217, // KNOCKING_OVER
    201, // SCORING_ALLIANCE
    97,  // IDLE_UP
    112, // ABOVE_LOADING
    157, // ABOVE_SCORING_ALLIANCE,
    257, // LOWEST_POSITION
    140, // TOP_OF_NEUTRAL
    165, // ABOVE_GOAL
    210, // SCORING_GOAL
};

Arm::Arm(pros::MotorGroup &motors, pros::Rotation &rotation, barc::Intake &intake)
    : motors(motors), rotation(rotation), intake(intake) {
  motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
  rotation.set_data_rate(5);
  rotation.set_position(0);
}

void Arm::setState(ArmState state) {
  if (!enabled)
    return;

  logMessage(TRACE, "%d, %d, %f, %f\n", this->state, state, armPosition[state],
             armPosition[this->state]);

  /*
  // run intake reverse when moving from loading position to any higher position
  if ((this->state == LOADING || this->state == LOADING_FROM_TOP) &&
      armPosition[state] > armPosition[this->state]) {
    logMessage(TRACE, "REVERSE\n");
    intake.setDirection(REVERSE);
    if (!intake.getTaskEnabled())
      intake.move();
    pros::delay(40);
    intake.setDirection(STOPPED);
    if (!intake.getTaskEnabled())
      intake.move();
  }
  */

  if ((state == LOADING || state == LOADING_FROM_TOP) &&
      armPosition[this->state] > armPosition[state]) {
    state = LOADING_FROM_TOP;
  } else if ((state == LOADING || state == LOADING_FROM_TOP) &&
             armPosition[this->state] < armPosition[state]) {
    state = LOADING;
  }

  if (state == LOADING_FROM_TOP || state == LOADING || state == IDLE_DOWN) {
    if (yoinker_enabled) {
      toggle_yoinker();
    }
  }

  this->state = state;

  logMessage(DEBUG, "Set arm state to %d\n", state);
}

ArmState Arm::getState() { return state; }

ArmState Arm::nextState() {
  switch (state) {
  case IDLE_DOWN:
    return LOADING;
  case LOADING:
    return ABOVE_LOADING;
  case LOADING_FROM_TOP:
    return ABOVE_LOADING;
  case ABOVE_LOADING:
    return SCORING_NEUTRAL;
  case SCORING_NEUTRAL:
    return KNOCKING_OVER;
  case KNOCKING_OVER:
    return KNOCKING_OVER;
  default:
    return KNOCKING_OVER;
  }
}

ArmState Arm::prevState() {
  if (!enabled) {
    double currentPosition = rotation.get_position() / 100.0;
    if (currentPosition > armPosition[SCORING_NEUTRAL]) {
      return SCORING_NEUTRAL;
    } else {
      return LOADING;
    }
  }

  switch (state) {
  case KNOCKING_OVER:
    return SCORING_NEUTRAL;
  case SCORING_NEUTRAL:
    return ABOVE_LOADING;
  case LOADING:
    return IDLE_DOWN;
  case LOADING_FROM_TOP:
    return IDLE_DOWN;
  case IDLE_DOWN:
    return IDLE_DOWN;
  case ABOVE_LOADING:
    return LOADING;
  default:
    return LOADING;
  }
}

void Arm::setEnabled(bool enabled) { this->enabled = enabled; }

bool Arm::isEnabled() { return enabled; }

void Arm::setTaskEnabled(bool taskEnabled) { this->taskEnabled = taskEnabled; }

void Arm::moveArm() {
  if (!enabled)
    return;

  double currentPosition = rotation.get_position() / 100.0;
  double aimedPosition = armPosition[state];

  double diff = currentPosition - aimedPosition;

  double diffToStartPLoop = 50.0;
  int maxVoltage = 70;
  if (state != LOADING) {
    diffToStartPLoop = 70.0;
    maxVoltage = 127;
  }
  double speed = -((diff / diffToStartPLoop) * maxVoltage); // P loop

  double exitRange = 0.5;
  if (state != LOADING) {
    exitRange = 3.0;
  }
  if (std::abs(diff) > exitRange) {
    motors.move(speed);
  } else {
    motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    motors.move(0);
  }
}

void Arm::move(std::int32_t voltage) { motors.move(voltage); }

void Arm::run() {
  if (armTask == nullptr) {
    armTask = new pros::Task{[&] {
      uint32_t last = pros::c::millis();
      while (true) {
        if (taskEnabled) {
          moveArm();
        }

        pros::c::task_delay_until(&last, 10);
      }
    }};
  }
}