#include "subsystems/drive.h"

void drive::driveLoopCode(void* params){
    drive* Drive = static_cast<drive*>(params);
    float throttle, turn, axis1Value, axis3Value;
    const float toVolt = 0.12;
    while(true){
        axis1Value = Drive->Controller->Axis1.value();
        axis3Value = Drive->Controller->Axis3.value();
        turn = std::fabs(axis1Value) < Drive->turnDeadzone ? 0 : axis1Value*Drive->turnSpeed;
        throttle = std::fabs(axis3Value) < Drive->driveDeadzone ? 0 : axis3Value*Drive->driveSpeed;
        Drive->leftDrive->spin(vex::fwd, (throttle+turn)*toVolt, vex::volt);
        Drive->rightDrive->spin(vex::fwd, (throttle-turn)*toVolt, vex::volt);
        vex::this_thread::sleep_for(5);
    }
}

void drive::startDriveControl(){
    driveLoop = vex::thread(driveLoopCode, this);
}