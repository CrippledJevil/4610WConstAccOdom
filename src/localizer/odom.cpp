#include "localizer/odom.h"

float odomPod::getDelta(){
    float prevPos = currentPos;
    currentPos = pod->position(vex::degrees);
    return currentPos-prevPos;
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
    prevTime = vex::timer::systemHighResolution();
}

void odom::update(void* params){
    odom* This = static_cast<odom*>(params);
    while(true){
        float currentTime = vex::timer::systemHighResolution();
        float loopTime = (currentTime - This->prevTime)/1e6;
        This->prevTime = currentTime;
        float deltaV = utils::degToRad(This->verticalPod->getDelta()) * This->verticalPod->wheelDiameter / 2;
        float deltaH = utils::degToRad(This->horizontalPod->getDelta()) * This->horizontalPod->wheelDiameter / 2;
        float deltaHeading = This->inertial->heading() - This->currentPos.theta;
        float relDeltaX = deltaV - (deltaHeading * This->verticalPod->offset);
        float relDeltaY = deltaH - (deltaHeading * This->horizontalPod->offset);
        Pose2d relDelta = Pose2d(relDeltaX, relDeltaY, deltaHeading);

        float arx = (relDeltaX*This->lastLoop - This->lastRelativeDelta.x*loopTime)/(loopTime*This->lastLoop*This->lastLoop + loopTime*loopTime*This->lastLoop);
        double vrx = relDeltaX/loopTime - arx*loopTime;
        double ary = (relDeltaY*This->lastLoop - This->lastRelativeDelta.y*loopTime)/(loopTime*This->lastLoop*This->lastLoop + loopTime*loopTime*This->lastLoop);
        double vry = relDeltaY/loopTime - ary*loopTime;
        double arh = (deltaHeading*This->lastLoop - This->lastRelativeDelta.theta*loopTime)/(loopTime*This->lastLoop*This->lastLoop + loopTime*loopTime*This->lastLoop);
        double vrh = deltaHeading/loopTime - arh*loopTime;
        
        This->lastRelativeDelta = relDelta;
        This->lastLoop = loopTime;
        //Adaptive quadrature
        //currPose.x += xQuadrature.evaluateCos(FIDELITY, 0, loopTime, 0) - yQuadrature.evaluateSin(FIDELITY, 0, loopTime, 0);
        //currPose.y += yQuadrature.evaluateCos(FIDELITY, 0, loopTime, 0) + xQuadrature.evaluateSin(FIDELITY, 0, loopTime, 0);
        //currPose.heading += deltaHeading;
    }
}