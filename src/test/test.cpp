#include "main.h"
#include "barc/intake.hpp"
#include "barc/log.hpp"
#include "barc/test.hpp"
#include "config.hpp"
#include "pros/misc.h"
#include "pros/rtos.hpp" 


int motor_Left_back = 13;
int motor_Left_middle = 12;
int motor_Left_front = 11;
int motor_Right_back = 14;
int motor_Right_middle = 15;
int motor_Right_front = 16;

drive_distance_t drive_distance;
void test_drive_distance() {
    drive_distance = drive_distance_t(motor_Left_back, motor_Left_middle, motor_Left_front,
                                      motor_Right_back, motor_Right_middle, motor_Right_front);
    drive_distance.set_target(24); // Set target distance
    drive_distance.start(); // Start the drive distance task
    turn_to_heading_t turn_to_heading;
    turn_to_heading = turn_to_heading_t(motor_Left_back, motor_Left_middle, motor_Left_front,
                                         motor_Right_back, motor_Right_middle, motor_Right_front);
    turn_to_heading.set_target(90); // Set target heading
    turn_to_heading.start(); // Start the turn to heading task]
    while (drive_distance.is_running() || turn_to_heading.is_running()) {
        pros::delay(10); // Wait for tasks to complete
    }
    drive_distance.stop(); // Stop the drive distance task
    turn_to_heading.stop(); // Stop the turn to heading task
    logMessage(INFO, "Drive distance and turn to heading tests completed successfully.\n");
   drive_distance = drive_distance_t(motor_Left_back, motor_Left_middle, motor_Left_front,
                                      motor_Right_back, motor_Right_middle, motor_Right_front);
    drive_distance.set_target(16.968); // Set target distance
    drive_distance.start(); // Start the drive distance task
   



}