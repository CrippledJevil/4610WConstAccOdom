#pragma once
#include "vex.h"
#include "utils.h"
#include <algorithm>
#include <vector>
#include <iostream>

struct modifierToggle{
    const vex::controller::button* buttonPtr;
    bool isActive;
    modifierToggle(const vex::controller::button& button, bool active) : buttonPtr(&button), isActive(active) {}
    modifierToggle(const vex::controller::button& button) : buttonPtr(&button), isActive(false) {}
    modifierToggle() : buttonPtr(nullptr), isActive(false) {}
    bool operator ==(const modifierToggle& other) const {
        return (buttonPtr == other.buttonPtr) && (isActive == other.isActive);
    }
};

struct modifierVal{
    modifierToggle* togglePtr;
    bool value;
    modifierVal(bool val, modifierToggle& toggle) : togglePtr(&toggle), value(val) {}
    bool operator ==(const modifierVal& other) const {
        return (togglePtr == other.togglePtr) && (value == other.value);
    }
};

struct motorVal{
    float speed;
    vex::motor* motorPtr;
    motorVal(float spd, vex::motor& motor) : speed(spd), motorPtr(&motor) {}
    bool operator ==(const motorVal& other) const {
        return (speed == other.speed) && (motorPtr == other.motorPtr);
    }
};

struct pneumaticVal{
    bool value;
    vex::digital_out* pistonPtr;
    pneumaticVal(bool val, vex::digital_out& piston) : value(val), pistonPtr(&piston) {}
    bool operator ==(const pneumaticVal& other) const {
        return (value == other.value) && (pistonPtr == other.pistonPtr);
    }
};

struct intakeSetting{
    std::vector<motorVal> motorSettings;
    std::vector<pneumaticVal> pneumaticSettings;
    const vex::controller::button* controlButton;
    std::vector<modifierVal> modifierSettings;
    intakeSetting(std::vector<motorVal> motors, std::vector<pneumaticVal> pneumatics, const vex::controller::button* button, std::vector<modifierVal> modifiers)
        : motorSettings(motors), pneumaticSettings(pneumatics), controlButton(button), modifierSettings(modifiers) {}
    intakeSetting(std::vector<motorVal> motors, std::vector<pneumaticVal> pneumatics, const vex::controller::button* button)
        : motorSettings(motors), pneumaticSettings(pneumatics), controlButton(button), modifierSettings({}) {}
    intakeSetting(std::vector<motorVal> motors, std::vector<pneumaticVal> pneumatics)
        : motorSettings(motors), pneumaticSettings(pneumatics), controlButton(nullptr), modifierSettings({}) {}
    bool operator ==(const intakeSetting& other) const {
        return (motorSettings == other.motorSettings) &&
               (pneumaticSettings == other.pneumaticSettings) &&
               (controlButton == other.controlButton) &&
               (modifierSettings == other.modifierSettings);
    }
};

class IntakeMgr{
    public:
        IntakeMgr(std::vector<intakeSetting> modes) : intakeModes(modes) {
            for(int i = 0; i < modes.size(); i++){
                if(modes[i].modifierSettings.empty()) continue;
                for(int j = 0; j < modes[i].modifierSettings.size(); j++){
                    if(modes[i].modifierSettings[j].togglePtr->buttonPtr == nullptr) continue;
                    if(std::find(driverModifiers.begin(), driverModifiers.end(), *(modes[i].modifierSettings[j].togglePtr)) != driverModifiers.end()) continue;
                    driverModifiers.push_back(*(modes[i].modifierSettings[j].togglePtr));
                }
            }
            intakeSet = intakeModes.empty() ? 0 : static_cast<int>(intakeModes.size()) - 1;
            intakeControlThread = vex::thread(&IntakeMgr::intakeControlLoop, this);
        };
        void startDriverIntakeControl();
        int intakeSet; //Default to Stop (initialized in ctor)
    private:
        std::vector<intakeSetting> intakeModes;
        std::vector<modifierToggle> driverModifiers;
        vex::thread intakeControlThread;
        vex::thread driverIntakeControlThread;
        std::vector<vex::thread> intakeModifierThreads;
        static void intakeControlLoop(void* arg);
        static void driverIntakeControlLoop(void* arg);
        static void intakeModifierLoop(void* arg);
        static void findAndSetIntakeMode(intakeSetting mode, void* arg);
};