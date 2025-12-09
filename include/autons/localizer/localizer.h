#pragma once
#include "vex.h"
#include "utils.h"
#include "autons/localizer/lidar.h"
#include "autons/localizer/odom.h"

class localizer{
    public:
        Pose2d Pos;
        vex::mutex PosMutex;
        Pose2d getPose();
        void setPos(Pose2d newPos);
        lidarLocalizer lidarLocal;
        odom odomLocal;
        vex::thread* trackingThread;
        vex::inertial* imu;
        float maxRotation;
        localizer(odom Odom, lidarLocalizer LidarLocal, vex::inertial* Inertial, float maxRot) :
            Pos(0,0,0),
            lidarLocal(LidarLocal),
            odomLocal(Odom),
            imu(Inertial),
            maxRotation(maxRot)
            {};
        ~localizer() {
            if (trackingThread != nullptr) {
                trackingThread->join();
                delete trackingThread;
                trackingThread = nullptr;
            }
        };
        void startTracking();
        static void trackingTask(void* params);
};