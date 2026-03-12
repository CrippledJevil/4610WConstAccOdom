#include "subsystems/intakeMgr.h"

void IntakeMgr::startDriverIntakeControl(){
    for(int i = 0; i < driverModifiers.size(); i++)
        intakeModifierThreads.push_back(vex::thread(&IntakeMgr::intakeModifierLoop, &driverModifiers[i]));
    driverIntakeControlThread = vex::thread(&IntakeMgr::driverIntakeControlLoop, this);
}
void IntakeMgr::startIntakeControl(){
    if(!intakeControlThread.joinable()){
        intakeControlThread = vex::thread(&IntakeMgr::intakeControlLoop, this);
    }
}
void IntakeMgr::startUnjammer(){
    if(unjammerActive.load()) return;      // already running
    unjammerActive.store(true);
    std::cout << "starting unjammer thread" << std::endl;
    unjamThread = vex::thread(&IntakeMgr::unjamLoop, this);
}

void IntakeMgr::stopUnjammer(){
    // signal the loop to exit; the thread will clear the list itself
    unjammerActive.store(false);
    std::cout << unjammerActive.load() << std::endl;
    unjamThread.interrupt();
    for(int k = 0; k < this->unjamList.size(); k++)this->unjamList[k] = false;
    // note: vex::thread doesn't provide a portable join/stop API in this codebase,
    // so callers simply leave the thread running until it self-terminates.
}

void IntakeMgr::intakeControlLoop(void* arg){
    IntakeMgr* This = static_cast<IntakeMgr*>(arg);
    intakeSetting currentSetting = This->intakeModes[This->intakeSet];
    bool currentState;
    std::cout << "intake control thread started" << std::endl;
    while(true){
        currentSetting = This->intakeModes[This->intakeSet];
        bool inUnjamableMode = (This->unjammerActive.load() && This->intakeSet < This->unjamModeCount);
        for(int i = 0; i < currentSetting.motorSettings.size(); i++){
            float speed = currentSetting.motorSettings[i].speed;
            if(inUnjamableMode && i < This->unjamList.size() && This->unjamList[i]){
                // reverse whatever the current requested speed is to free the jam
                speed = -speed;
            }
            currentSetting.motorSettings[i].motorPtr->spin(vex::fwd, utils::toVolt(speed), vex::volt);
        }
        for(int i = 0; i < currentSetting.pneumaticSettings.size(); i++){
            currentState = currentSetting.pneumaticSettings[i].pistonPtr->value();
            if(currentState != currentSetting.pneumaticSettings[i].value)
                currentSetting.pneumaticSettings[i].pistonPtr->set(currentSetting.pneumaticSettings[i].value);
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

void IntakeMgr::unjamLoop(void* arg){
    IntakeMgr* This = static_cast<IntakeMgr*>(arg);
    std::vector<int> currentPositions;

    // we assume the first mode defines how many motors we care about for unjamming;
    // resize both helper vectors so the subscript operators are safe.
    size_t motorCount = 0;
    if(!This->intakeModes.empty()) motorCount = This->intakeModes[0].motorSettings.size();
    currentPositions.resize(motorCount);
    // unjamList should already have been sized in the ctor, but protect against
    // accidental misuse by resizing here as well.
    This->unjamList.resize(motorCount);

    std::cout << "unjam thread started" << std::endl;
    while(This->unjammerActive.load()){
        int currentMode = This->intakeSet;           // refresh each iteration
        if(currentMode < This->unjamModeCount){
            for(size_t i = 0; i < motorCount; i++){
                currentPositions[i] = This->intakeModes[currentMode].motorSettings[i].motorPtr->position(vex::rotationUnits::deg);
            }
            vex::task::sleep(75);
            for(size_t j = 0; j < motorCount; j++){
                int pos = This->intakeModes[currentMode].motorSettings[j].motorPtr->position(vex::rotationUnits::deg);
                if(fabs(pos - currentPositions[j]) < 5){
                    This->unjamList[j] = true;
                }
                else{
                    This->unjamList[j] = false;
                }
            }
        }
        vex::task::sleep(5);
    }
    for(int k = 0; k < This->unjamList.size(); k++)This->unjamList[k] = false;
}