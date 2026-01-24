#include "subsystems/pistonHold.h"

void pistonHold::pistonControl(void* params){
    pistonHold* pneumatic = static_cast<pistonHold*>(params);
    pneumatic->piston->set(pneumatic->defaultState);
        while (true) {
        if (pneumatic->Button->pressing()) {
            pneumatic->piston->set(!pneumatic->defaultState);
        } else {
            pneumatic->piston->set(pneumatic->defaultState);
        }
        vex::this_thread::sleep_for(5);
    }
}

void pistonHold::startDriveControl(){
    pistonControlLoop = vex::thread(pistonHold::pistonControl, this);
}