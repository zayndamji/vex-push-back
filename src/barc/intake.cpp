#include "barc/intake.hpp"
#include "autons.h"
#include "barc/log.hpp"
#include "pros/motors.h"

using namespace barc;

Intake::Intake(pros::MotorGroup &motors, pros::Optical &optical, pros::adi::Pneumatics &piston)
    : motors(motors), optical(optical), piston(piston) {
  motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
  optical.set_led_pwm(100);
  optical.set_integration_time(10);
}

void Intake::setMaxRPM(std::int32_t maxRPM) { this->maxRPM = maxRPM; }

void Intake::setTaskEnabled(bool taskEnabled) { this->taskEnabled = taskEnabled; }

bool Intake::getTaskEnabled() { return taskEnabled; }

void Intake::run() {
  if (intakeTask == nullptr) {
    intakeTask = new pros::Task{[&] {
      uint32_t last = pros::c::millis();
      while (true) {
        if (taskEnabled) {
          if (colorSortEnabled) {
            // check_two_rings();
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

void Intake::setDirection(IntakeDirection direction) { this->direction = direction; }

void Intake::move() {
  switch (direction) {
  case FORWARDS:
    if (usingVelocity) {
      motors.move_velocity(maxRPM);
    } else {
      motors.move(127);
    }
    // motors.move(127);
    break;
  case REVERSE:
    if (usingVelocity) {
      motors.move_velocity(-maxRPM);
    } else {
      motors.move(-127);
    }
    // motors.move(-127);
    break;
  case STOPPED:
    motors.move(0);
    break;
  }
}

bool Intake::getColorSortEnabled() { return colorSortEnabled; }

void Intake::setColorSortEnabled(bool colorSortEnabled) {
  this->colorSortEnabled = colorSortEnabled;
}

bool Intake::getUsingVelocity() { return usingVelocity; }

void Intake::setUsingVelocity(bool usingVelocity) { this->usingVelocity = usingVelocity; }

AllianceColor Intake::get_current_color() {
  double hue = optical.get_hue();
  double saturation = optical.get_saturation();

  AllianceColor current_color = NONE;
  if ((hue > 340 || hue < 10) && saturation > 0.35) {
    current_color = RED;
  } else if ((hue > 170 && hue < 225) && saturation > 0.40) {
    current_color = BLUE;
  }

  // if detected object is far, then it's not a ring
  if (optical.get_proximity() < 45) {
    current_color = NONE;
  }

  // logMessage(TRACE, "%lf, %lf, %d, %d\n", hue, saturation, current_color,
  // optical.get_proximity());

  if (current_color == RED || current_color == BLUE) {
    last_detected_color = current_color;
  }

  return current_color;
}

// bool two_rings_sensed = false;
// int two_rings_sensed_count = 0;
// int ms_with_two_rings = 0;
// void Intake::check_two_rings() {
//   if (motors.get_current_draw() > 2500) {
//     two_rings_sensed_count++;
//     if (two_rings_sensed_count >= 5) {
//       two_rings_sensed = true;
//       setUsingVelocity(true);
//       setMaxRPM(0);
//       logMessage(DEBUG, "Ring, %d\n", two_rings_sensed_count);
//     }
//   } else {
//     two_rings_sensed_count = 0;
//   }

//   if (two_rings_sensed && ms_with_two_rings >= 300) {
//     two_rings_sensed = false;
//     two_rings_sensed_count = 0;
//     ms_with_two_rings = 0;
//     logMessage(DEBUG, "No more second ring\n", two_rings_sensed_count);
//   }

//   if (two_rings_sensed && direction == FORWARDS) {
//     ms_with_two_rings += 10;
//   }
// }

void Intake::colorSort() {
  AllianceColor current_color = get_current_color();

  if (direction == STOPPED) {
    motors.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
    motors.move(0);
  } else if (direction == REVERSE) {
    motors.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    // motors.move(-127);
    if (usingVelocity) {
      motors.move_velocity(-maxRPM);
    } else {
      motors.move(-127);
    }
  } else if (current_color == color || current_color == NONE) {
    if (direction == FORWARDS) {
      motors.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
      // motors.move(127);
      if (usingVelocity) {
        motors.move_velocity(maxRPM);
      } else {
        motors.move(127);
      }
    }
  } else {
    motors.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);

    while (current_color != color && current_color != NONE && colorSortEnabled) {
      logMessage(TRACE, "Sensed ring type %d\n", current_color);
      while (direction == FORWARDS && current_color != NONE && colorSortEnabled) {
        if (usingVelocity) {
          motors.move_velocity(maxRPM);
        } else {
          motors.move(127);
        }
        current_color = get_current_color();
        // logMessage(TRACE, "%d, %d\n", current_color);
        pros::delay(10);
      }

      logMessage(TRACE, "Ring type %d is above optical sensor\n", current_color);
      double rotations = motors.get_position();
      while (direction == FORWARDS && std::abs(motors.get_position() - rotations) < 120 &&
             current_color != color && colorSortEnabled) {
        if (usingVelocity) {
          motors.move_velocity(maxRPM);
        } else {
          motors.move(127);
        }
        current_color = get_current_color();
        pros::delay(10);
      }

      current_color = get_current_color();
    }

    logMessage(TRACE, "Stopping intake\n");
    int iterator = 0;
    motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    while (direction == FORWARDS && iterator < 25 && colorSortEnabled) {
      motors.move(0);
      pros::delay(10);
      iterator++;
    }
    motors.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);

    logMessage(TRACE, "Pausing color sort\n");
    iterator = 0;
    while (direction == FORWARDS && iterator < 5 && colorSortEnabled) {
      if (usingVelocity) {
        motors.move_velocity(maxRPM);
      } else {
        motors.move(127);
      }
      pros::delay(10);
      iterator++;
    }

    logMessage(TRACE, "Back to normal\n");
  }
}