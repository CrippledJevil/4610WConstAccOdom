#pragma once
#include "vex.h"
#include "utils.h"
#include "autons/localizer/lidar.h"
#include "autons/localizer/odom.h"

class localizer{
    public:
        Pose2d Pos;
        Pose2d getPos();
        void setPos(Pose2d newPos);
        lidarLocalizer lidarLocal;
        odom odomLocal;
        vex::thread* trackingThread;
        localizer(odom Odom, lidarLocalizer LidarLocal) :
            Pos(0,0,0),
            lidarLocal(LidarLocal),
            odomLocal(Odom)
            {};
        void startTracking();
        static void trackingTask(void* params);
};