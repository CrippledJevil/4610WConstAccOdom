#include "subsystems/intakeMgr.h"

void IntakeMgr::startDriverIntakeControl(){
    std::cout << intakeModes.size() << std::endl;
    for(int i = 0; i < driverModifiers.size(); i++) intakeModifierThreads.push_back(vex::thread(&IntakeMgr::intakeModifierLoop, &driverModifiers[i]));
    driverIntakeControlThread = vex::thread(&IntakeMgr::driverIntakeControlLoop, this);
}

void IntakeMgr::intakeControlLoop(void* arg){
    IntakeMgr* This = static_cast<IntakeMgr*>(arg);
    intakeSetting currentSetting = This->intakeModes[This->intakeSet];
    bool currentState;
    while(true){
        currentSetting = This->intakeModes[This->intakeSet];
        for(int i = 0; i < currentSetting.motorSettings.size(); i++){
            currentSetting.motorSettings[i].motorPtr->spin(vex::fwd, utils::toVolt(currentSetting.motorSettings[i].speed), vex::volt);
        }
        for(int i = 0; i < currentSetting.pneumaticSettings.size(); i++){
            currentState = currentSetting.pneumaticSettings[i].pistonPtr->value();
            if(currentState != currentSetting.pneumaticSettings[i].value) currentSetting.pneumaticSettings[i].pistonPtr->set(currentSetting.pneumaticSettings[i].value);
        }
        vex::this_thread::sleep_for(50);
    }
}

void IntakeMgr::driverIntakeControlLoop(void* arg){
    IntakeMgr* This = static_cast<IntakeMgr*>(arg);
    std::vector<intakeSetting> validIntakeModes;
    while(true){
        for(int i = 0; i < This->intakeModes.size(); i++){
            if(This->intakeModes[i].controlButton != nullptr){
                if(This->intakeModes[i].controlButton->pressing()){
                    validIntakeModes.push_back(This->intakeModes[i]);
                }
            }
        }
        if(validIntakeModes.empty()){
            This->intakeSet = This->intakeModes.size() - 1; //Set to Stop
        }
        else if(validIntakeModes.size() == 1){
            findAndSetIntakeMode(validIntakeModes[0], This);
        }
        else{
            for(int i = 0; i < validIntakeModes.size(); i++){
                bool allModifiersMatch = true;
                std::vector<modifierVal> modifiers = validIntakeModes[i].modifierSettings;
                for(int j = 0; j < modifiers.size(); j++){
                    if(This->driverModifiers[j].isActive != modifiers[j].value){
                        allModifiersMatch = false;
                        break;
                    }
                }
                if(allModifiersMatch){
                    findAndSetIntakeMode(validIntakeModes[i], This);
                    break;
                }
            }
        }
        validIntakeModes.clear();
        vex::this_thread::sleep_for(5);
    }
}

void IntakeMgr::findAndSetIntakeMode(intakeSetting mode, void* arg){
    IntakeMgr* This = static_cast<IntakeMgr*>(arg);
    for(int i = 0; i < This->intakeModes.size(); i++){
        if(mode == This->intakeModes[i]){
            This->intakeSet = i;
            break;
        }
    }
}

void IntakeMgr::intakeModifierLoop(void* arg){
    std::cout << "Modifier Thread Started" << std::endl;
    modifierToggle* toggle = static_cast<modifierToggle*>(arg);
    while (true) {
        if (toggle->buttonPtr->pressing()) {
            toggle->isActive = !toggle->isActive;
            while(toggle->buttonPtr->pressing()) vex::this_thread::sleep_for(5);
        }
        vex::this_thread::sleep_for(5);
    }
}