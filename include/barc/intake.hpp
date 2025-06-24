#pragma once

#include "api.hpp"
#include "pros/adi.hpp"
#include "pros/motors.hpp"
#include "pros/optical.hpp"

namespace barc {

enum IntakeDirection { INTAKE = 0, SCORE_CENTER, SCORE_LONG, OUTTAKE, ANTI_JAM_LONG, OFF };

class Intake {
public:
  Intake(pros::Motor &front, pros::Motor &storage, pros::Motor &top, pros::Optical &optical);

  void setFrontVoltage(int voltage);
  void setStorageVoltage(int voltage);
  void setTopVoltage(int voltage);

  void setDirection(IntakeDirection direction);

  bool getColorSortEnabled();
  void setColorSortEnabled(bool colorSortEnabled);
  void colorSort();
  AllianceColor get_current_color();

  void move();
  void move(IntakeDirection direction);

  void setTaskEnabled(bool taskEnabled);
  bool getTaskEnabled();
  void run();

  AllianceColor last_detected_color = NONE;

private:
  pros::Motor &front;
  pros::Motor &storage;
  pros::Motor &top;

  int frontVoltage = 127;
  int storageVoltage = 127;
  int topVoltage = 127;

  pros::Optical &optical;
  volatile bool colorSortEnabled = false;

  IntakeDirection direction = OFF;

  volatile bool taskEnabled = false;
  pros::Task *intakeTask = nullptr;
};

} // namespace barc