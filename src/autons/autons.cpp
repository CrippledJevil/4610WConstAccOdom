#include "autons/autons.h"
using namespace PIDs;
void LeftSide72(bool teamColor) {
    // Autonomous code for Left Side 72-point routine
}

void RightSide72(bool teamColor) {
    // Autonomous code for Right Side 72-point routine
}

void Solo339(bool teamColor) {
    // Autonomous code for Solo 3+3+9 routine
}

void Skills(bool teamColor) {
    // Autonomous code for Skills routine
}

void drivePIDTuning(){
    driveToPoint({48, 24}, 10, 100, 100, 5000, false, false, false);
    Controller.Screen.setCursor(2,1);
    Controller.Screen.print("Reached Point 1");
    driveToPoint({12, 24}, 10, 100, 100, 5000, true, false, false);
}

void turnPIDTuning(){
    turnToAngle(90, 5, 100, 5000, true, false);
}