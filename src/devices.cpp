#include "devices.h"

//Controller and Brain
vex::controller Controller = vex::controller();
vex::brain Brain = vex::brain();

//Drivetrain Motors
vex::motor L1 = vex::motor(vex::PORT12, vex::ratio6_1, true);
vex::motor L2 = vex::motor(vex::PORT11, vex::ratio6_1, false);
vex::motor L3 = vex::motor(vex::PORT10, vex::ratio6_1, true);
vex::motor R1 = vex::motor(vex::PORT19, vex::ratio6_1, false);
vex::motor R2 = vex::motor(vex::PORT21, vex::ratio6_1, false);
vex::motor R3 = vex::motor(vex::PORT20, vex::ratio6_1, true);

//Grouped Drive Motors
vex::motor_group leftDrive = vex::motor_group(L1, L2, L3);
vex::motor_group rightDrive = vex::motor_group(R1, R3);

//Intake Motors
vex::motor bottomStage600 = vex::motor(vex::PORT16, vex::ratio6_1, true);
vex::motor bottomStage = vex::motor(vex::PORT9, vex::ratio18_1, true);
vex::motor topStage = vex::motor(vex::PORT18, vex::ratio18_1, false);

//Pneumatics
vex::digital_out hood = vex::digital_out(Brain.ThreeWirePort.A);
vex::digital_out lift = vex::digital_out(Brain.ThreeWirePort.G);
vex::digital_out tongue = vex::digital_out(Brain.ThreeWirePort.E);
vex::digital_out wing = vex::digital_out(Brain.ThreeWirePort.B);

//Pods
vex::rotation vertical = vex::rotation(vex::PORT15);
vex::rotation horizontal = vex::rotation(vex::PORT7, true);

//Inertial
vex::inertial imu = vex::inertial(vex::PORT8, vex::left);

//Localizer Lidar Sensors
vex::distance frontDistance = vex::distance(vex::PORT13);
vex::distance backDistance = vex::distance(vex::PORT12);
vex::distance leftDistance = vex::distance(vex::PORT5);
vex::distance rightDistance = vex::distance(vex::PORT3);

//Intake Color sensors
vex::optical colorSortTongue = vex::optical(vex::PORT14);