#pragma once

#include "pros/adi.hpp"
#include "pros/motor_group.hpp"
#include "pros/optical.hpp"

namespace barc {

enum AllianceColor { NONE = 0, RED, BLUE };

enum IntakeDirection { STOPPED = 0, FORWARDS, REVERSE };

class Intake {
public:
  Intake(pros::MotorGroup &motors, pros::Optical &optical, pros::adi::Pneumatics &piston);

  void setMaxRPM(std::int32_t maxRPM);

  void setDirection(IntakeDirection direction);
  bool getUsingVelocity();
  void setUsingVelocity(bool usingVelocity);
  void move();

  bool getColorSortEnabled();
  void setColorSortEnabled(bool colorSortEnabled);
  void colorSort();
  AllianceColor get_current_color();

  // void check_two_rings();

  void setTaskEnabled(bool taskEnabled);
  bool getTaskEnabled();
  void run();

  AllianceColor last_detected_color = NONE;

private:
  pros::MotorGroup &motors;
  pros::Optical &optical;
  pros::adi::Pneumatics &piston;

  std::int32_t maxRPM = 550;
  IntakeDirection direction = STOPPED;

  volatile bool colorSortEnabled = false;
  volatile bool usingVelocity = true;

  volatile bool taskEnabled = false;
  pros::Task *intakeTask = nullptr;
};

} // namespace barc