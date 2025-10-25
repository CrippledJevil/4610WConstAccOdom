#include "subsystems/intakeMgr.h"

void intakeMgr::intakeSpinner(void* params){
    intakeMgr* Manager = static_cast<intakeMgr*>(params);
    while(true){
        intakeSetting toSpin = Manager->intakeSettings[Manager->intakeSet];
        for(int i = 0; i < toSpin.speeds.size(); i++){
            toSpin.speeds[i].motor->spin(vex::fwd, utils::toVolt(toSpin.speeds[i].motorSpeed), vex::volt);
        }
        for(int i = 0; i < toSpin.pistons.size(); i++){
            toSpin.pistons[i].pneumatic->set(toSpin.pistons[i].pneumaticValue);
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
                continue;
            }
        }
        Manager->intakeSet = intakeValues::stop;
        vex::task::sleep(5);
    }
}

void intakeMgr::startDriveControl(){
    intakeSpin = new vex::thread(driverIntakeMgr, this);
}