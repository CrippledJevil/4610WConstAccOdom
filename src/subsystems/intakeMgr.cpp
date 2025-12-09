#include "subsystems/intakeMgr.h"

void intakeMgr::intakeSpinner(void* params){
    intakeMgr* Manager = static_cast<intakeMgr*>(params);
    while(true){
        intakeSetting toSpin = Manager->intakeSettings[Manager->intakeSet];
        if(Manager->intakeSet==intakeValues::topScoring&&!lift.value()) toSpin = Manager->intakeSettings[intakeValues::midScoring];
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
                    vex::task::sleep(5);
                }
            }
        }
        vex::task::sleep(5);
    }
}

void intakeMgr::driverIntakeMgr(void* params){
    intakeMgr* Manager = static_cast<intakeMgr*>(params);
    while(true){
        for(int i = 0; i < Manager->intakeSettings.size(); i++){
            if(Manager->intakeSettings[i].Button != nullptr && Manager->intakeSettings[i].Button->pressing()){
                Manager->intakeSet = static_cast<intakeValues>(i);
                goto end;
            }
        }
        Manager->intakeSet = intakeValues::stop;
        end:
        vex::task::sleep(5);
    }
}

void intakeMgr::colorSortTask(void* params){
    intakeMgr* Manager = static_cast<intakeMgr*>(params);
    if(Manager->colorSort != nullptr) Manager->colorSort->startDetecting();
    else return;
    while(true){
        if(Manager->intakeSet != intakeValues::colorSort){
            vex::task::sleep(5);
            continue;
        }
        if(Manager->team&&Manager->colorSort->isBlue()){
            Manager->colorSortPiston->set(false);
            vex::task::sleep(Manager->waitMs);
            continue;
        } 
        if(!Manager->team&&Manager->colorSort->isRed()){
            Manager->colorSortPiston->set(false);
            vex::task::sleep(Manager->waitMs);
            continue;
        }
        Manager->colorSortPiston->set(true);
        vex::task::sleep(5);
    }
}

void intakeMgr::startDriveControl(){
    intakeSpin = new vex::thread(driverIntakeMgr, this);
}