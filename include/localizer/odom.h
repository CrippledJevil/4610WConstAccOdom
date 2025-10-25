#include "vex.h"
#include "utils.h"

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
            inertial(i)
            {};
        void setPos(Pose2d pos);
        Pose2d getPos();
        void startTracking();
        static void update(void* params);
};
