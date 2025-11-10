#include "autons/localizer/odom.h"

float odomPod::getDelta(){
    float prevPos = currentPos;
    currentPos = pod->position(vex::degrees);
    return currentPos-prevPos;
}

float adaptiveQuadrature::fcos(float t) {
    if (t == 0) {
        return vel[0]*cos(heading[0]);
    }
    double v = 0;
    for (int i = 0; i < velLen; i ++)
        v += vel[i] * pow(t,i);
    double h = 0;
    for (int i = 0; i < headingLen; i ++)
        h += heading[i] * pow(t,i);
    return v*cos(h);
}

float adaptiveQuadrature::fsin(float t) {
    if (t == 0) {
        return vel[0]*sin(heading[0]);
    }
    double v = 0;
    for (int i = 0; i < velLen; i ++)
        v += vel[i] * pow(t,i);
    double h = 0;
    for (int i = 0; i < headingLen; i ++)
        h += heading[i] * pow(t,i);
    return v*sin(h);
}

float adaptiveQuadrature::evaluateCos(float eps, float t1, float t2, int level) {
    float s1 = (t2-t1)*(fcos(t1)+4.0*fcos((t1+t2)/2.0)+fcos(t2))/6.0;
    float s2 = (t2-t1)*(fcos(t1)+4.0*fcos(0.75*t1+0.25*t2)+2.0*fcos(0.5*t1+0.5*t2)+4.0*fcos(0.25*t1+0.75*t2)+fcos(t2))/12.0;
    if (fabs(s2-s1) <= eps) {
        return s2;
    }
    if (level > 10) {
        return s2;
    }
    return evaluateCos(eps/2.0,t1,(t1+t2)/2.0,level+1) + evaluateCos(eps/2.0,(t1+t2)/2.0,t2,level+1);
}

float adaptiveQuadrature::evaluateSin(float eps, float t1, float t2, int level) {
    float s1 = (t2-t1)*(fsin(t1)+4.0*fsin((t1+t2)/2.0)+fsin(t2))/6.0;
    float s2 = (t2-t1)*(fsin(t1)+4.0*fsin(0.75*t1+0.25*t2)+2.0*fsin(0.5*t1+0.5*t2)+4.0*fsin(0.25*t1+0.75*t2)+fsin(t2))/12.0;
    if (fabs(s2-s1) <= eps) {
        return s2;
    }
    if (level > 10) {
        return s2;
    }
    return evaluateSin(eps/2.0,t1,(t1+t2)/2.0,level+1) + evaluateSin(eps/2.0,(t1+t2)/2.0,t2,level+1);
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

void odom::movePos(Pose2d delta){
    currentPosMutex.lock();
    currentPos = currentPos + delta;
    currentPosMutex.unlock();
}

void odom::update(void* params){
    odom* This = static_cast<odom*>(params);
    while(true){
        //Store currPose at the beginning of the loop to check for pose updates mid loop later
        Pose2d currPose = This->currentPos;
        //Get current time and find the time since the last loop
        float currentTime = vex::timer::systemHighResolution();
        float loopTime = (currentTime - This->prevTime)/1e6;
        
        // Protect against zero or negative time deltas
        if (loopTime <= 0) {
            loopTime = 0.001; // Use a small positive value instead
        }
        //Get the change in position of each sensor
        float deltaV = utils::degToRad(This->verticalPod->getDelta()) * This->verticalPod->wheelDiameter / 2;
        float deltaH = utils::degToRad(This->horizontalPod->getDelta()) * This->horizontalPod->wheelDiameter / 2;
        float deltaHeading = This->inertial->heading() - This->currentPos.theta;
        //Calculate the X and Y movement relative to the robot
        float relDeltaX = deltaV - (deltaHeading * This->verticalPod->offset);
        float relDeltaY = deltaH - (deltaHeading * This->horizontalPod->offset);
        //Create a Pose2d representing the relative change in position
        Pose2d relDelta = Pose2d(relDeltaX, relDeltaY, deltaHeading);

        printf("Debug Values:\n");
        printf("loopTime: %f, lastLoop: %f\n", loopTime, This->lastLoop);
        printf("relDeltaX: %f, lastRelativeDelta.x: %f\n", relDeltaX, This->lastRelativeDelta.x);
        printf("relDeltaY: %f, lastRelativeDelta.y: %f\n", relDeltaY, This->lastRelativeDelta.y);
        printf("deltaHeading: %f, lastRelativeDelta.theta: %f\n", deltaHeading, This->lastRelativeDelta.theta);
        
        // Calculate denominators first to check for zero
        float denomX = (loopTime * This->lastLoop * This->lastLoop + loopTime * loopTime * This->lastLoop);
        float denomY = denomX;  // Same denominator for Y
        float denomH = denomX;  // Same denominator for heading

        printf("Denominator: %f\n", denomX);

        // Only calculate if denominator is not too close to zero
        float arx = 0, vrx = 0, ary = 0, vry = 0, arh = 0, vrh = 0;
        if (fabs(denomX) > 1e-6) {
            arx = (relDeltaX*This->lastLoop - This->lastRelativeDelta.x*loopTime)/denomX;
            vrx = relDeltaX/loopTime - arx*loopTime;
            
            ary = (relDeltaY*This->lastLoop - This->lastRelativeDelta.y*loopTime)/denomY;
            vry = relDeltaY/loopTime - ary*loopTime;
            
            arh = (deltaHeading*This->lastLoop - This->lastRelativeDelta.theta*loopTime)/denomH;
            vrh = deltaHeading/loopTime - arh*loopTime;
        } else {
            printf("Warning: Denominator too close to zero!\n");
        }

        printf("Acceleration/Velocity:\n");
        printf("arx: %f, vrx: %f\n", arx, vrx);
        printf("ary: %f, vry: %f\n", ary, vry);
        printf("arh: %f, vrh: %f\n", arh, vrh);
        //Sets up the adaptive quadrature to integrate the position changes
        float velCoeffs[] = {vrx, 2*arx};
        float velCoeffsY[] = {vry, 2*ary};
        float headingCoeffs[] = {This->currentPos.theta, vrh, arh};
        
        adaptiveQuadrature xQuadrature(velCoeffs, headingCoeffs, 2, 3);
        adaptiveQuadrature yQuadrature(velCoeffsY, headingCoeffs, 2, 3);
        //Attempt to lock the mutex, and check if the pose has been updated mid loop
        This->currentPosMutex.lock();

        if(currPose != This->currentPos){
            // Pose was updated mid-loop, skip this iteration
            This->currentPosMutex.unlock();
            continue;
        }
        //Update the global position based on the integrated values
        float dx = xQuadrature.evaluateCos(1e-8, 0, loopTime, 0) - yQuadrature.evaluateSin(1e-8, 0, loopTime, 0);
        float dy = yQuadrature.evaluateCos(1e-8, 0, loopTime, 0) + xQuadrature.evaluateSin(1e-8, 0, loopTime, 0);
        
        printf("Position updates:\n");
        printf("dx: %f, dy: %f\n", dx, dy);
        
        if (isnan(dx) || isnan(dy)) {
            printf("Warning: NaN detected in position updates!\n");
        } else {
            This->currentPos.x += dx;
            This->currentPos.y += dy;
            This->currentPos.theta += deltaHeading;
        }
        //Unlock the Mutex
        This->currentPosMutex.unlock();
        //Update time and previous deltas
        This->prevTime = currentTime;
        This->lastLoop = loopTime;

        This->lastRelativeDelta = relDelta;
        // Sleep for a short duration to prevent excessive CPU usage
        vex::this_thread::sleep_for(20);
    }
}