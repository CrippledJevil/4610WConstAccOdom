#include "autons/localizer/odom.h"

float odomPod::getDelta(){
    float prevPos = currentPos;
    currentPos = pod->position(vex::degrees);
    return currentPos-prevPos;
}

void odomPod::reset(){
    currentPos = 0;
    pod->resetPosition();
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
    inertial->setHeading(Pos.theta, vex::degrees);
    trackingThread.interrupt();
    startTracking();
    currentPosMutex.unlock();
}

Pose2d odom::getPos(){
    return currentPos;
}

void odom::startTracking(){
    verticalPod->reset();
    horizontalPod->reset();
    leftDrive.resetPosition();
    rightDrive.resetPosition();
    prevTime = vex::timer::systemHighResolution();
    lastLoop = 0.01;
    trackingThread = vex::thread(update, this);
}

void odom::updateTest(void* params){
    odom* This = static_cast<odom*>(params);
    while(true){
        float VDelta = This->verticalPod->getDelta();
        float HDelta = This->horizontalPod->getDelta();
        float relDeltaV = utils::degToRad(VDelta) * This->verticalPod->wheelDiameter / 2;
        float relDeltaH = utils::degToRad(HDelta) * This->horizontalPod->wheelDiameter / 2;
        float deltaHeading = utils::degToRad(std::round((utils::wrapAngle180(This->inertial->heading() - This->currentPos.theta))*100)/100);
        float VOffset = deltaHeading * This->verticalPod->offset;
        float HOffset = deltaHeading * This->horizontalPod->offset;
        relDeltaV = relDeltaV + VOffset;
        relDeltaH = relDeltaH + HOffset;
        This->currentPosMutex.lock();
        This->currentPos.theta = This->inertial->heading();
        float dx = relDeltaV*cos(utils::degToRad(This->currentPos.theta)) - relDeltaH*sin(utils::degToRad(This->currentPos.theta));
        float dy = relDeltaV*sin(utils::degToRad(This->currentPos.theta)) + relDeltaH*cos(utils::degToRad(This->currentPos.theta));
        This->currentPos.x += dx;
        This->currentPos.y += dy;
        This->currentPosMutex.unlock();
        std::cout << "\033[2J\033[1;1H";
        std::cout << "Odom Values:" << std::endl;
        std::cout << "VDelta: " << VDelta << " HDelta: " << HDelta << std::endl;
        std::cout << "relDeltaV: " << relDeltaV << " relDeltaH: " << relDeltaH << std::endl;
        std::cout << "VOffset: " << VOffset << " HOffset: " << HOffset << std::endl;
        std::cout << "deltaHeading: " << deltaHeading << std::endl;
        std::cout << "dx: " << dx << " dy: " << dy << std::endl;
        std::cout << "Final Pos - X: " << This->currentPos.x << " Y: " << This->currentPos.y << " Theta: " << This->currentPos.theta << std::endl;
        std::cout << "------------------------" << std::endl;
        vex::this_thread::sleep_for(50);
    }
}

void odom::update(void* params){
    odom* This = static_cast<odom*>(params);
    while(true){
        //Store currPose at the beginning of the loop to check for pose updates mid loop later
        Pose2d currPose = This->currentPos;
        //Get current time and find the time since the last loop
        float currentTime = vex::timer::systemHighResolution();
        float loopTime = (currentTime - This->prevTime)/1e6;
        float imuHeading = This->inertial->heading();
        //Get the change in position of each sensor
        float deltaV = utils::degToRad(This->verticalPod->getDelta()) * This->verticalPod->wheelDiameter / 2;
        // float deltaV = utils::degToRad((leftDrive.position(vex::degrees)+rightDrive.position(vex::degrees))/2 * 3/4* 3.25)/2;
        // float deltaH = utils::degToRad(This->horizontalPod->getDelta()) * This->horizontalPod->wheelDiameter / 2;
        float deltaH = 0;
        float deltaHeading = utils::degToRad(std::round((utils::wrapAngle180(imuHeading - currPose.theta))*100)/100);
        // float deltaHeading = 0;
        //Calculate the X and Y movement relative to the robot
        float relDeltaX = deltaV - (deltaHeading * This->verticalPod->offset);
        // float relDeltaX = deltaV;
        // float relDeltaY = deltaH - (deltaHeading * This->horizontalPod->offset);
        float relDeltaY = deltaH;
        //Create a Pose2d representing the relative change in position
        Pose2d relDelta = Pose2d(relDeltaX, relDeltaY, deltaHeading);
        
        // Calculate denominators first to check for zero
        float denom = (loopTime * This->lastLoop * This->lastLoop + loopTime * loopTime * This->lastLoop);

        // Only calculate if denominator is not too close to zero
        float arx = 0, vrx = 0, ary = 0, vry = 0, arh = 0, vrh = 0;
        arx = (relDeltaX*This->lastLoop - This->lastRelativeDelta.x*loopTime)/denom;
        vrx = relDeltaX/loopTime - arx*loopTime;

        ary = (relDeltaY*This->lastLoop - This->lastRelativeDelta.y*loopTime)/denom;
        vry = relDeltaY/loopTime - ary*loopTime;
        
        arh = (deltaHeading*This->lastLoop - This->lastRelativeDelta.theta*loopTime)/denom;
        vrh = deltaHeading/loopTime - arh*loopTime;

        //Sets up the adaptive quadrature to integrate the position changes
        float velCoeffs[] = {vrx, 2*arx};
        float velCoeffsY[] = {vry, 2*ary};
        float headingCoeffs[] = {utils::degToRad(This->currentPos.theta), vrh, arh};
        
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
        // std::cout << deltaHeading << " " << deltaV << " " << deltaH << std::endl;
        This->currentPos.x += dx;
        This->currentPos.y += dy;
        This->currentPos.theta = imuHeading;
        //Unlock the Mutex
        This->currentPosMutex.unlock();
        //Update time and previous deltas
        This->prevTime = currentTime;
        This->lastLoop = loopTime;

        This->lastRelativeDelta = relDelta;
        // Sleep for a short duration to prevent excessive CPU usage
        leftDrive.resetPosition();
        rightDrive.resetPosition();
        vex::this_thread::sleep_for(10);
    }
}