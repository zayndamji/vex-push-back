#pragma once

#include "pros/adi.hpp"
#include "pros/motors.hpp"

namespace barc {

enum IntakeDirection { INTAKE = 0, SCORE_CENTER, SCORE_LONG, OUTTAKE, ANTI_JAM_LONG, OFF };

class Intake {
public:
  Intake(pros::Motor &front, pros::Motor &storage, pros::Motor &top);

  void setVoltage(int voltage);
  void move();
  void move(IntakeDirection direction);

private:
  pros::Motor &front;
  pros::Motor &storage;
  pros::Motor &top;

  int voltage = 127;

  IntakeDirection direction = OFF;
};

} // namespace barc