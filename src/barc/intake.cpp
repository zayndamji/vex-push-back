#include "barc/intake.hpp"
#include "api.hpp"
#include "config.hpp"
#include "pros/motors.h"
#include "pros/optical.hpp"

using namespace barc;

Intake::Intake(pros::Motor &front, pros::Motor &storage, pros::Motor &top, pros::Optical &optical)
    : front(front), storage(storage), top(top), optical(optical) {
  front.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
  storage.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
  top.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);

  optical.set_led_pwm(100);
  optical.set_integration_time(10);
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
    top.move(0.3 * -topVoltage);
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

void Intake::setDirection(IntakeDirection direction) { this->direction = direction; }

void Intake::setTaskEnabled(bool taskEnabled) { this->taskEnabled = taskEnabled; }

bool Intake::getTaskEnabled() { return taskEnabled; }

void Intake::run() {
  if (intakeTask == nullptr) {
    intakeTask = new pros::Task{[&] {
      uint32_t last = pros::c::millis();
      while (true) {
        if (taskEnabled) {
          if (colorSortEnabled) {
            colorSort();
          } else {
            move();
          }
        }

        pros::c::task_delay_until(&last, 10);
      }
    }};
  }
}

bool Intake::getColorSortEnabled() { return colorSortEnabled; }

void Intake::setColorSortEnabled(bool colorSortEnabled) { this->colorSortEnabled = colorSortEnabled; }

AllianceColor Intake::get_current_color() {
  double hue = optical.get_hue();
  double saturation = optical.get_saturation();

  AllianceColor current_color = NONE;
  if ((hue > 340 || hue < 10)) {
    current_color = RED;
  } else if ((hue > 180 && hue < 225)) {
    current_color = BLUE;
  }

  // if detected object is far, then it's not a block
  if (optical.get_proximity() < 100) {
    current_color = NONE;
  }

  if (optical.get_proximity() >= 100) {
    logMessage(TRACE, "%lf, %lf, %d, %d\n", hue, saturation, current_color, optical.get_proximity());
  }

  if (current_color == RED || current_color == BLUE) {
    last_detected_color = current_color;
  }

  return current_color;
}

void Intake::colorSort() {
  AllianceColor current_color = get_current_color();

  if (direction != INTAKE) {
    move();
  } else if (current_color == color || current_color == NONE) {
    move();
  } else {
    while (current_color != color && current_color != NONE && colorSortEnabled) {
      logMessage(TRACE, "Sensed ring type %d\n", current_color);

      double deg = front.get_position();
      while (direction == INTAKE && std::abs(front.get_position() - deg) < 400 && current_color != color &&
             colorSortEnabled) {
        front.move(127);
        storage.move(-127);
        top.move(127);
        current_color = get_current_color();
        pros::delay(10);
      }

      deg = front.get_position();
      while (direction == INTAKE && std::abs(front.get_position() - deg) < 2400 && current_color != color &&
             colorSortEnabled) {
        front.move(127);
        storage.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
        storage.move(0);
        top.move(127);
        current_color = get_current_color();
        pros::delay(10);
      }

      storage.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);

      current_color = get_current_color();
    }

    logMessage(TRACE, "Back to normal\n");
  }
}