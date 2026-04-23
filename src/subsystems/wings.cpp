#include "subsystems/wings.h"

void Wings::wingControl(void* params){
    Wings* wings = static_cast<Wings*>(params);
    wings->wing1->set(true);
    bool wing1val = true;
    bool wing2val = wings->wing2->value();
        while (true) {
        if (wings->Button1->pressing()) {
            wing1val = !wing1val;
            wings->wing1->set(wing1val);
            if(!wing1val) {
                wing2val = false;
                wings->wing2->set(false);
            }
            while(wings->Button1->pressing()) vex::this_thread::sleep_for(5);
        }
        if (wings->Button2->pressing()) {
            wing2val = !wing2val;
            wings->wing2->set(wing2val);
            if(wing2val) {
                wing1val = true;
                wings->wing1->set(true);
            }
            while(wings->Button2->pressing()) vex::this_thread::sleep_for(5);
        }
        vex::this_thread::sleep_for(5);
    }
}

void Wings::startDriveControl(){
    wingControlLoop = vex::thread(wingControl, this);
}