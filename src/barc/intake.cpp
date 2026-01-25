#include "barc/intake.hpp"
#include "api.hpp"
#include "config.hpp"
#include "pros/motors.h"
#include <algorithm>

using namespace barc;

Intake::Intake(pros::Motor &left, pros::Motor &right) : left(left), right(right) {
  left.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
  right.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
}

void Intake::setVoltage(int voltage) {
  this->voltage = voltage;
  move();
}

double Intake::getVelocity() {
  return std::min(std::abs(left.get_actual_velocity()), std::abs(right.get_actual_velocity()));
}

void Intake::move() {
  switch (direction) {
  case INTAKE:
    left.move(voltage);
    right.move(voltage);
    break;
  case OUTTAKE:
    left.move(-voltage);
    right.move(-voltage);
    break;
  case OFF:
    left.move(0);
    right.move(0);
    break;
  }
}

void Intake::move(IntakeDirection direction) {
  this->direction = direction;
  move();
}

void Intake::setDirection(IntakeDirection direction) { this->direction = direction; }

IntakeDirection Intake::getDirection() { return this->direction; }

void Intake::setTaskEnabled(bool taskEnabled) { this->taskEnabled = taskEnabled; }

bool Intake::getTaskEnabled() { return taskEnabled; }

void Intake::run() {
  if (intakeTask == nullptr) {
    intakeTask = new pros::Task{[&] {
      uint32_t last = pros::c::millis();
      while (true) {
        if (taskEnabled) {
          move();
        }

        pros::c::task_delay_until(&last, 10);
      }
    }};
  }
}