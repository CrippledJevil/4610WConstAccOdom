#include "devices.h"

//Controller and Brain
vex::controller Controller = vex::controller();
vex::brain Brain = vex::brain();

//Drivetrain Motors
vex::motor L1 = vex::motor(vex::PORT11, vex::ratio6_1, true);
vex::motor L2 = vex::motor(vex::PORT13, vex::ratio6_1, true);
vex::motor L3 = vex::motor(vex::PORT14, vex::ratio6_1, false);
vex::motor R1 = vex::motor(vex::PORT16, vex::ratio6_1, true);
vex::motor R2 = vex::motor(vex::PORT17, vex::ratio6_1, false);
vex::motor R3 = vex::motor(vex::PORT19, vex::ratio6_1, false);

//Grouped Drive Motors
vex::motor_group leftDrive = vex::motor_group(L1, L2, L3);
vex::motor_group rightDrive = vex::motor_group(R1, R2, R3);

//Intake Motors
vex::motor bottomStage = vex::motor(vex::PORT12, vex::ratio6_1, true);
vex::motor topStage = vex::motor(vex::PORT20, vex::ratio18_1, true);

//Pneumatics
vex::digital_out hood = vex::digital_out(Brain.ThreeWirePort.H);
vex::digital_out lift = vex::digital_out(Brain.ThreeWirePort.B);
vex::digital_out tongue = vex::digital_out(Brain.ThreeWirePort.A);
vex::digital_out wing = vex::digital_out(Brain.ThreeWirePort.G);
vex::digital_out frontWing = vex::digital_out(Brain.ThreeWirePort.D);
vex::digital_out midGoalDescore = vex::digital_out(Brain.ThreeWirePort.F);

//Pods
vex::rotation vertical = vex::rotation(vex::PORT15, false);
vex::rotation horizontal = vex::rotation(vex::PORT16, true);

//Inertial
vex::inertial imu = vex::inertial(vex::PORT18, vex::left);

//Localizer Lidar Sensors
vex::distance frontDistance = vex::distance(vex::PORT10);
vex::distance backDistance = vex::distance(vex::PORT18);
vex::distance leftDistance = vex::distance(vex::PORT1);
vex::distance rightDistance = vex::distance(vex::PORT21);

//Intake Color sensors
vex::optical colorSortTongue = vex::optical(vex::PORT13);