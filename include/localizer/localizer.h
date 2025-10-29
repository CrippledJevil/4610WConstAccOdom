#pragma once
#include "vex.h"
#include "utils.h"
#include "localizer/lidar.h"
#include "localizer/odom.h"

class localizer{
    public:
        Pose2d Pos;
        Pose2d getPos();
        void setPos(Pose2d newPos);
        lidarLocalizer lidarLocal;
        odom odomLocal;
        vex::thread trackingThread;
        localizer(odom Odom, lidarLocalizer LidarLocal) :
            odomLocal(Odom),
            lidarLocal(LidarLocal),
            Pos(0,0,0)
            {};
        void startTracking();
        static void trackingTask(void* params);
};