#pragma once
#include "vex.h"
#include "utils.h"
#include <cmath>

class drive{
    public:
        vex::motor_group* leftDrive;
        vex::motor_group* rightDrive;
        vex::controller* Controller;
        float driveSpeed;
        float turnSpeed;
        float driveDeadzone;
        float turnDeadzone;
        vex::thread driveLoop;
        void startDriveControlTank();
        void startDriveControlSplit();
        drive(vex::motor_group* l, vex::motor_group* r, vex::controller* c, float ds, float ts, float dd, float td) :
            leftDrive(l),
            rightDrive(r),
            Controller(c),
            driveSpeed(ds),
            turnSpeed(ts),
            driveDeadzone(dd),
            turnDeadzone(td)
        {};
    private:
        static void driveLoopCodeTank(void* params);
        static void driveLoopCodeSplit(void* params);
};