#pragma once
#include "vex.h"

extern vex::controller Controller;
extern vex::brain Brain;

extern vex::motor L1;
extern vex::motor L2;
extern vex::motor L3;
extern vex::motor R1;
extern vex::motor R2;
extern vex::motor R3;

extern vex::motor_group leftDrive;
extern vex::motor_group rightDrive;

extern vex::motor bottomStage600;
extern vex::motor bottomStage;
extern vex::motor topStage;

extern vex::digital_out hood;
extern vex::digital_out lift;
extern vex::digital_out wing;
extern vex::digital_out tongue;
extern vex::digital_out colorSortFlap;
extern vex::digital_out rake;

extern vex::rotation vertical;
extern vex::rotation horizontal;

extern vex::inertial imu;

extern vex::distance frontDistance;
extern vex::distance backDistance;
extern vex::distance leftDistance;
extern vex::distance rightDistance;

extern vex::optical colorSortIntake;
extern vex::optical colorSortTongue;