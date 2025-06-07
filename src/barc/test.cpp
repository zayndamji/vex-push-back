#include "barc/test.hpp"
#include "config.hpp"
#include "intake.hpp"
#include "pros/misc.hpp"
#include <cmath>

using namespace barc;

void barc::trackDistanceOverDefinedTime(Chassis &chassis, Odometry &odometry, int voltage, int ms) {
  printf("Time (ms),X (in),Y (in),Theta (deg),Distance (in)\n");

  uint32_t start = pros::c::millis();
  Pose startPose = odometry.getPose();

  chassis.setMovementsEnabled(false);
  chassis.move(voltage);

  uint32_t last = pros::c::millis();
  while ((last - start) <= ms) {
    Pose pose = odometry.getPose();

    printf("%d,%f,%f,%f,%f\n", last - start, pose.x, pose.y, pose.theta, pose.distance(startPose));

    pros::c::task_delay_until(&last, 10);
  }
}

void barc::colorSortTest(Chassis &chassis) {
  intake.setColorSortEnabled(true);
  intake.setTaskEnabled(true);

  toggle_clamp();
  pros::delay(400);

  intake.setDirection(barc::FORWARDS);
  chassis.move(40);
  pros::delay(8000);
  chassis.move(0);
  intake.setDirection(STOPPED);
}

void barc::trackDistanceDriverControl(Chassis &chassis, Odometry &odometry,
                                      pros::Controller &controller) {
  double sumOfDistance = 0;
  double oldX = 0, oldY = 0;
  bool isEnabled = false;

  while (true) {
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
      Pose pose = odometry.getPose();
      double error = sqrt(pow(pose.x - 24, 2) + pow(pose.y - 24, 2));
      printf("%lf,(%lf %lf %lf),%lf,%lf%%\n", sumOfDistance, pose.x, pose.y, pose.theta, error,
             error / sumOfDistance * 100);

      odometry.setPose({24, 24, 90}, false);
      sumOfDistance = 0;
      oldX = 24;
      oldY = 24;

      isEnabled = !isEnabled;
    }

    if (!isEnabled) {
      continue;
    }

    Pose pose = odometry.getPose();
    double x = pose.x;
    double y = pose.y;

    sumOfDistance += sqrt(pow((x - oldX), 2) + pow((y - oldY), 2));

    oldX = x;
    oldY = y;

    int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

    chassis.arcade(leftY, rightX);

    pros::delay(20);
  }
}