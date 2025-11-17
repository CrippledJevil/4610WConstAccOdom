#include "autons/localizer/localizer.h"

void localizer::setPos(Pose2d newPos){
    Pos = newPos;
    odomLocal.setPos(newPos);
}

Pose2d localizer::getPos(){
    return Pos;
}

void localizer::startTracking(){
    trackingThread = new vex::thread(localizer::trackingTask, this);
}

void localizer::trackingTask(void* params){
    localizer* This = static_cast<localizer*>(params);
    while(true){
        Pose2d odomPos = This->odomLocal.getPos();
        Pose2d lidarDelta = This->lidarLocal.getLidarDeltas(odomPos);
        if(lidarDelta == Pose2d(0,0,0)){
            This->Pos = odomPos;
            vex::this_thread::sleep_for(10);
            printf("Lidar Delta: X: %.2f Y: %.2f Theta: %.2f\n", lidarDelta.x, lidarDelta.y, lidarDelta.theta);
            continue;
        }
        printf("Lidar Delta: X: %.2f Y: %.2f Theta: %.2f\n", lidarDelta.x, lidarDelta.y, lidarDelta.theta);
        This->Pos = odomPos + lidarDelta;
        This->odomLocal.setPos(This->Pos);
        vex::this_thread::sleep_for(10);
    }
}