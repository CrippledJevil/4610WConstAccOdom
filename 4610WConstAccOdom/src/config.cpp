#include "config.h"

vex::motor L1 = vex::motor(vex::PORT1, vex::ratio6_1, false);
vex::motor L2 = vex::motor(vex::PORT2, vex::ratio6_1, false);
vex::motor L3 = vex::motor(vex::PORT3, vex::ratio6_1, false);
vex::motor R1 = vex::motor(vex::PORT4, vex::ratio6_1, false);
vex::motor R2 = vex::motor(vex::PORT5, vex::ratio6_1, false);
vex::motor R3 = vex::motor(vex::PORT6, vex::ratio6_1, false);

vex::motor_group leftDrive = vex::motor_group(L1, L2, L3);
vex::motor_group rightDrive = vex::motor_group(R1, R2, R3);

drive Drive = drive(leftDrive, rightDrive, 1.0f, 1.0f, 5.0f, 5.0f);