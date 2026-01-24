#pragma once
#include "vex.h"
#include <iostream>

class pistonHold
{
    public:
        vex::digital_out* piston;
        const vex::controller::button* Button;
        vex::thread pistonControlLoop;
        bool defaultState;
        void startDriveControl();
        pistonHold(vex::digital_out* p, const vex::controller::button* b, bool defaultS = false) :
            piston(p),
            Button(b),
            defaultState(defaultS)
            {};
    private:
        static void pistonControl(void* params);
};