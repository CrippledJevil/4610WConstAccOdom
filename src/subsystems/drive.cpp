#include "subsystems/drive.h"

void drive::driveLoopCodeSplit(void* params){
    drive* Drive = static_cast<drive*>(params);
    float throttle, turn, axis1Value, axis3Value;
    while(true){
        axis1Value = Drive->Controller->Axis1.value();
        axis3Value = Drive->Controller->Axis3.value();
        turn = std::fabs(axis1Value) < Drive->turnDeadzone ? 0 : axis1Value*Drive->turnSpeed;
        throttle = std::fabs(axis3Value) < Drive->driveDeadzone ? 0 : axis3Value*Drive->driveSpeed;
        Drive->leftDrive->spin(vex::fwd, utils::toVolt(throttle+turn), vex::volt);
        Drive->rightDrive->spin(vex::fwd, utils::toVolt(throttle-turn), vex::volt);
        vex::this_thread::sleep_for(5);
    }
}

void drive::driveLoopCodeTank(void* params){
    drive* Drive = static_cast<drive*>(params);
    float leftSpeed, rightSpeed, leftAxisValue, rightAxisValue;
    while(true){
        leftAxisValue = Drive->Controller->Axis3.value();
        rightAxisValue = Drive->Controller->Axis2.value();
        leftSpeed = std::fabs(leftAxisValue) < Drive->driveDeadzone ? 0 : leftAxisValue*Drive->driveSpeed;
        rightSpeed = std::fabs(rightAxisValue) < Drive->driveDeadzone ? 0 : rightAxisValue*Drive->driveSpeed;
        Drive->leftDrive->spin(vex::fwd, utils::toVolt(leftSpeed), vex::volt);
        Drive->rightDrive->spin(vex::fwd, utils::toVolt(rightSpeed), vex::volt);
        vex::this_thread::sleep_for(5);
    }
}

void drive::startDriveControlTank(){
    leftDrive->setStopping(vex::coast);
    rightDrive->setStopping(vex::coast);
    driveLoop = vex::thread(driveLoopCodeTank, this);
}

void drive::startDriveControlSplit(){
    leftDrive->setStopping(vex::coast);
    rightDrive->setStopping(vex::coast);
    driveLoop = vex::thread(driveLoopCodeSplit, this);
}