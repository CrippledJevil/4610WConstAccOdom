#pragma once
#include "vex.h"
#include <vector>
#include <iostream>
#include "utils.h"
#include "subsystems/colorSort.h"
#include "devices.h"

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
        vex::thread* colorSortThread;
        colorSorter* colorSort;
        vex::digital_out* colorSortPiston;
        intakeValues intakeSet;
        bool team;
        int waitMs;
        static void intakeSpinner(void* params);
        static void driverIntakeMgr(void* params);
        static void colorSortTask(void* params);
        void startDriveControl();
        void colorSortTask();
        intakeMgr(std::vector<intakeSetting> i, colorSorter* colorSorter, bool team, int waitMs, vex::digital_out* colorSortPiston) :
            intakeSettings(i),
            colorSort(colorSorter),
            intakeSet(intakeValues::stop),
            waitMs(waitMs),
            team(team),
            colorSortPiston(colorSortPiston)
            {
                intakeSpin = new vex::thread(intakeSpinner, this);
                colorSortThread = new vex::thread(colorSortTask, this);
            };
};