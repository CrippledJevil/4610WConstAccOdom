#pragma once
#include "vex.h"
#include "config.h"
#include <vector>

struct motorVal{
    float motorSpeed;
    vex::motor* motor;
};

struct pneumaticVal{
    bool pneumaticValue;
    vex::digital_out* pneumatic;
};

struct intakeSetting{
    std::vector<motorVal> speeds;
    std::vector<pneumaticVal> pistons;
    const vex::controller::button* Button;
    intakeSetting(std::vector<motorVal> s, std::vector<pneumaticVal> p, const vex::controller::button* b) :
        speeds(s),
        pistons(p),
        Button(b)
    {};
};

class intakeMgr{
    public:
        std::vector<intakeSetting> intakeSettings;
        vex::thread* intakeSpin;
        intakeValues intakeSet;
        static void intakeSpinner(void* params);
        static void driverIntakeMgr(void* params);
        void startDriver();
        intakeMgr(std::vector<intakeSetting> i) :
            intakeSettings(i),
            intakeSet(intakeValues::stop)
            {
                intakeSpin = new vex::thread(intakeSpinner, this);
            };
};