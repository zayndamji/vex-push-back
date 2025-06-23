#include "barc/intake.hpp"

using namespace barc;

Intake::Intake(pros::Motor &front, pros::Motor &storage, pros::Motor &top) : front(front), storage(storage), top(top) {
  front.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
  storage.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
  top.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
}

void Intake::setTopVoltage(int voltage) {
  this->topVoltage = voltage;
  move();
}

void Intake::setStorageVoltage(int voltage) {
  this->storageVoltage = voltage;
  move();
}

void Intake::setFrontVoltage(int voltage) {
  this->frontVoltage = voltage;
  move();
}

void Intake::move() {
  switch (direction) {
  case INTAKE:
    front.move(frontVoltage);
    storage.move(storageVoltage);
    top.move(0);
    break;
  case SCORE_CENTER:
    front.move(frontVoltage);
    storage.move(-storageVoltage);
    top.move(-topVoltage);
    break;
  case SCORE_LONG:
    front.move(frontVoltage);
    storage.move(-storageVoltage);
    top.move(topVoltage);
    break;
  case OUTTAKE:
    front.move(-frontVoltage);
    storage.move(-storageVoltage);
    top.move(0);
    break;
  case ANTI_JAM_LONG:
    front.move(frontVoltage);
    storage.move(storageVoltage);
    top.move(topVoltage);
    break;
  case OFF:
    front.move(0);
    storage.move(0);
    top.move(0);
    break;
  }
}

void Intake::move(IntakeDirection direction) {
  this->direction = direction;
  move();
}