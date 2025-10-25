#include "localizer/odom.h"

float odomPod::getDelta(){
    float temp = currentPos;
    currentPos = pod->position(vex::degrees);
    return currentPos-temp;
}

void odom::setPos(Pose2d Pos){
    currentPosMutex.lock();
    currentPos = Pos;
    currentPosMutex.unlock();
}

Pose2d odom::getPos(){
    return currentPos;
}

void odom::startTracking(){
    trackingThread = vex::thread(update, this);
}

void odom::update(void* params){
    odom* This = static_cast<odom*>(params);
}