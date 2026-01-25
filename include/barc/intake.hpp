#pragma once

#include "pros/adi.hpp"
#include "pros/motors.hpp"
#include "pros/optical.hpp"

namespace barc {

enum IntakeDirection { INTAKE = 0, OUTTAKE, OFF };

class Intake {
public:
  Intake(pros::Motor &left, pros::Motor &right);

  void setVoltage(int voltage);
  double getVelocity();

  void setDirection(IntakeDirection direction);
  IntakeDirection getDirection();

  void move();
  void move(IntakeDirection direction);

  void setTaskEnabled(bool taskEnabled);
  bool getTaskEnabled();
  void run();

private:
  pros::Motor &left;
  pros::Motor &right;

  int voltage = 127;

  IntakeDirection direction = OFF;

  volatile bool taskEnabled = false;
  pros::Task *intakeTask = nullptr;
};

} // namespace barc