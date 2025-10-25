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
    odomPod* verticalPod;
    odomPod* horizontalPod;
    vex::inertial* inertial;
    Pose2d currentPos;
    vex::thread trackingThread;
    vex::mutex currentPosMutex;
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
