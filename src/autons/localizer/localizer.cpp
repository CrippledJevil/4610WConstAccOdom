#include "autons/localizer/localizer.h"

void localizer::setPos(Pose2d newPos){
    Pos = newPos;
    odomLocal.setPos(newPos);
}

Pose2d localizer::getPos(){
    return Pos;
}

void localizer::startTracking(){
    odomLocal.startTracking();
    prevHeading = imu->heading(vex::degrees);
    trackingThread = new vex::thread(localizer::trackingTask, this);
}

void localizer::trackingTask(void* params){
    localizer* This = static_cast<localizer*>(params);
    while(true){
        Pose2d odomPos = This->odomLocal.getPos();
        float currentHeading = This->imu->heading(vex::degrees);
        float angularVel = fabs(currentHeading - This->prevHeading) / 0.015f;
        if(angularVel > This->maxAngularVel){
            printf("GATED: angVel=%.1f deg/s (max=%.1f), heading=%.1f prev=%.1f\n", angularVel, This->maxAngularVel, currentHeading, This->prevHeading);
            This->prevHeading = currentHeading;
            This->Pos = odomPos;
            vex::this_thread::sleep_for(15);
            continue;
        }
        printf("CALL: angVel=%.1f deg/s (max=%.1f), heading=%.1f prev=%.1f\n", angularVel, This->maxAngularVel, currentHeading, This->prevHeading);
        Pose2d lidarDelta = This->lidarLocal.getLidarDeltas(odomPos);
        if(lidarDelta == Pose2d(0,0,0)){
            This->Pos = odomPos;
            vex::this_thread::sleep_for(15);
            continue;
        }
        This->Pos = odomPos + lidarDelta;
        This->odomLocal.setPos(This->Pos);
        This->prevHeading = This->imu->heading(vex::degrees);
        vex::this_thread::sleep_for(15);
    }
}