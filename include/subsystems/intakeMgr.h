#pragma once
#include "vex.h"
#include <vector>
#include <iostream>
#include "utils.h"

enum intakeValues {
    intake = 0,
    outtake = 1,
    topScoring = 2,
    midScoring = 3,
    colorSort = 4,
    stop = 5
};

struct motorVal{
    float motorSpeed;
    vex::motor* motor;
    motorVal(float s, vex::motor& m) :
        motorSpeed(s),
        motor(&m)
        {};
};

struct pneumaticVal{
    bool pneumaticValue;
    vex::digital_out* pneumatic;
    pneumaticVal(bool v, vex::digital_out& p) :
        pneumaticValue(v),
        pneumatic(&p)
        {};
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
        void startDriveControl();
        intakeMgr(std::vector<intakeSetting> i) :
            intakeSettings(i),
            intakeSet(intakeValues::stop)
            {
                intakeSpin = new vex::thread(intakeSpinner, this);
            };
};