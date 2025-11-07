#include "subsystems/intakeMgr.h"

void intakeMgr::intakeSpinner(void* params){
    intakeMgr* Manager = static_cast<intakeMgr*>(params);
    while(true){
        intakeSetting toSpin = Manager->intakeSettings[Manager->intakeSet];
        // Handle motors
        for(int i = 0; i < toSpin.speeds.size(); i++){
            toSpin.speeds[i].motor->spin(vex::fwd, utils::toVolt(toSpin.speeds[i].motorSpeed), vex::volt);
        }
        // Handle pistons with verification
        for(int i = 0; i < toSpin.pistons.size(); i++){
            if(toSpin.pistons[i].pneumatic != nullptr){
                bool currentState = toSpin.pistons[i].pneumatic->value();
                if(currentState != toSpin.pistons[i].pneumaticValue) {
                    toSpin.pistons[i].pneumatic->set(toSpin.pistons[i].pneumaticValue);
                    // Add a small delay after changing piston state
                    vex::task::sleep(10);
                }
            }
        }
        vex::task::sleep(5);
    }
}

void intakeMgr::driverIntakeMgr(void* params){
    intakeMgr* Manager = static_cast<intakeMgr*>(params);
    while(true){
        for(int i = 0; i < Manager->intakeSettings.size()-1; i++){
            if(Manager->intakeSettings[i].Button->pressing()){
                Manager->intakeSet = static_cast<intakeValues>(i);
                goto end;
            }
        }
        Manager->intakeSet = intakeValues::stop;
        end:
        vex::task::sleep(5);
    }
}

void intakeMgr::startDriveControl(){
    intakeSpin = new vex::thread(driverIntakeMgr, this);
}