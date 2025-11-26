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
        vex::inertial* imu;
        float prevHeading;
        float maxAngularVel;
        localizer(odom Odom, lidarLocalizer LidarLocal, vex::inertial* Inertial, float MaxAngularVel) :
            Pos(0,0,0),
            lidarLocal(LidarLocal),
            odomLocal(Odom),
            imu(Inertial),
            maxAngularVel(MaxAngularVel)
            {};
        void startTracking();
        static void trackingTask(void* params);
};