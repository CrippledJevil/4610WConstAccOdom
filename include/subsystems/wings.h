#pragma once
#include "vex.h"
#include <iostream>

class Wings
{
    public:
        vex::digital_out* wing1;
        vex::digital_out* wing2;
        const vex::controller::button* Button1;
        const vex::controller::button* Button2;
        vex::thread wingControlLoop;
        void startDriveControl();
        Wings(vex::digital_out* p, const vex::controller::button* b, vex::digital_out* p2, const vex::controller::button* b2) :
            wing1(p),
            Button1(b),
            wing2(p2),
            Button2(b2)
        {}
    private:
        static void wingControl(void* params);
};