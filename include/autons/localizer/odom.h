#pragma once
#include "vex.h"
#include "utils.h"
#include "devices.h"
#include <iostream>
#include <cmath>

class adaptiveQuadrature{
    private:
        float* vel;
        float* heading;
        int velLen;
        int headingLen;
        float fcos(float t);
        float fsin(float t);
    public:
        adaptiveQuadrature(float* a, float* b, int aLength, int bLength) :
            vel(a),
            heading(b),
            velLen(aLength),
            headingLen(bLength)
            {};
        float evaluateCos(float eps, float t1,  float t2, int level);
        float evaluateSin(float eps, float t1,  float t2, int level);
};

class odomPod{
    public:
        vex::rotation* pod;
        float wheelDiameter;
        float currentPos;
        float offset;
        odomPod(vex::rotation* p, float wd, float o) :
            pod(p),
            wheelDiameter(wd),
            offset(o)
            {};
        float getDelta();
        void reset();
};

class odom{
    public:
        odomPod* verticalPod;
        odomPod* horizontalPod;
        vex::inertial* inertial;
        Pose2d currentPos;
        Pose2d lastRelativeDelta;
        float lastLoop;
        vex::thread trackingThread;
        vex::mutex currentPosMutex;
        float prevTime;
        odom(odomPod* v, odomPod* h, vex::inertial* i) :
            verticalPod(v),
            horizontalPod(h),
            inertial(i),
            currentPos(0, 0, 0),
            lastRelativeDelta(0, 0, 0),
            lastLoop(0.001), // Initialize with a small non-zero value
            prevTime(vex::timer::systemHighResolution())
            {};
        void setPos(Pose2d pos);
        Pose2d getPos();
        void startTracking();
        static void updateTest(void* params);
        static void update(void* params);
};
