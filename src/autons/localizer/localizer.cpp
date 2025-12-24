#include "autons/localizer/localizer.h"

void localizer::setPos(Pose2d newPos){
    PosMutex.lock();
    Pos = newPos;
    PosMutex.unlock();
    odomLocal.setPos(newPos);
}

Pose2d localizer::getPose(){
    Pose2d p;
    PosMutex.lock();
    p = Pos;
    PosMutex.unlock();
    return p;
}

void localizer::startTracking(){
    odomLocal.startTracking();
    if (trackingThread != nullptr) {
        trackingThread->join();
        delete trackingThread;
    }
    trackingThread = new vex::thread(localizer::trackingTask, this);
}

void localizer::trackingTask(void* params){
    localizer* This = static_cast<localizer*>(params);
    while(true){
        Pose2d odomPos = This->odomLocal.getPos();
        // float currentHeading = This->imu->heading(vex::degrees);
        // if(This->imu->pitch(vex::degrees) > This->maxRotation || This->imu->roll(vex::degrees) > This->maxRotation){
        //     vex::this_thread::sleep_for(15);
        //     continue;
        // }
        // Point2d lidarDelta = This->lidarLocal.getLidarDeltas(odomPos);
        // if(lidarDelta == Point2d(0,0)){
        //     This->PosMutex.lock();
        //     This->Pos = odomPos;
        //     This->PosMutex.unlock();
        //     vex::this_thread::sleep_for(15);
        //     continue;
        // }
        This->Pos = odomPos;
        //This->odomLocal.addPointDelta(lidarDelta);
        vex::this_thread::sleep_for(15);
    }
}