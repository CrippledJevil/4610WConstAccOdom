#include "subsystems/pistonToggle.h"

void pistonToggle::pistonControl(void* params){
    pistonToggle* pneumatic = static_cast<pistonToggle*>(params);
    pneumatic->piston->set(pneumatic->defaultState);
        while (true) {
        if (pneumatic->Button->pressing()) {
            pneumatic->piston->set(!pneumatic->piston->value());
            while(pneumatic->Button->pressing()) vex::this_thread::sleep_for(5);
        }
        vex::this_thread::sleep_for(5);
    }
}

void pistonToggle::startDriveControl(){
    pistonControlLoop = vex::thread(pistonControl, this);
}