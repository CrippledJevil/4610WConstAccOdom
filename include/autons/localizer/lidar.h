#pragma once
#include "vex.h"
#include "utils.h"

struct lidar{
    vex::distance* sensor;
    Pose2d relSensorPos;
    lidar(vex::distance* s, float ox, float oy, float otheta) :
        sensor(s),
        relSensorPos(ox, oy, otheta)
        {};
};