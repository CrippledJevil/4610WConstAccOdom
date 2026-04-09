#include "autons/autonHelpers.h"

std::vector<vex::thread> autonHelpers::autonHelperThreads;
std::vector<autonHelpers::pistonDelayParams> autonHelpers::pistonParams;

colorSorter autonHelpers::initSorter(vex::optical* colorSensor, float minB, float maxB, float minR, float maxR) {
    colorSensor->setLight(vex::ledState::on);
    colorSensor->setLightPower(100);
    colorSorter sorter = colorSorter(colorSensor, minB, maxB, minR, maxR);
    sorter.startDetecting();
    return sorter;
}

void autonHelpers::initLocal(float x, float y, float heading) {
    PIDs::Localizer->setPos({x, y, heading});
    PIDs::Localizer->startTracking();
}

void autonHelpers::loadFromMatchloader(vex::distance* distSensor, float idleDist, colorSorter* sorter, bool color, int timeout, int postWait) {
    int count = 0;
    bool colorBad = false;
    vex::timer t = vex::timer();
    while(count < 3 && t.time(vex::msec) < timeout) {
        colorBad = (color && sorter->isBlue()) || (!color && sorter->isRed());
        if(colorBad||t.time(vex::msec) > timeout) break;
        while(distSensor->objectDistance(vex::inches) > idleDist && t.time(vex::msec) < timeout) {
            colorBad = (color && sorter->isBlue()) || (!color && sorter->isRed());
            if(colorBad) break;
            // std::cout << "Distance: " << distSensor->objectDistance(vex::inches) << " colorbad: " << colorBad << std::endl;
            vex::this_thread::sleep_for(5);
        }
        if(colorBad) break;
        count++;
        while(distSensor->objectDistance(vex::inches) < idleDist && t.time(vex::msec) < timeout) {
            colorBad = (color && sorter->isBlue()) || (!color && sorter->isRed());
            if(colorBad) break;
            // std::cout << "Distance: " << distSensor->objectDistance(vex::inches) << " colorbad: " << colorBad << std::endl;
            vex::this_thread::sleep_for(5);
        }
        if(colorBad) break;
    }
    vex::wait(postWait, vex::msec);
}

void autonHelpers::allocateMem(int a) {
    pistonParams.reserve(a);
    autonHelperThreads.reserve(a);
}

void autonHelpers::pistonDelay(vex::digital_out* piston, float xTarget, bool XorY, bool dir, bool state) {
    pistonParams.push_back(pistonDelayParams(piston, xTarget, XorY, dir, state));
    autonHelperThreads.push_back(vex::thread(pistonDelayThread, &pistonParams.back()));
}

void autonHelpers::pistonDelayThread(void* voidParams) {
    pistonDelayParams* params = static_cast<pistonDelayParams*>(voidParams);
    if(params->XorY) {
        if(params->direction) {
            while(PIDs::Localizer->getPos().x < params->target) {
                vex::this_thread::sleep_for(5);
            }
        } else {
            while(PIDs::Localizer->getPos().x > params->target) {
                vex::this_thread::sleep_for(5);
            }
        }
    } else {
        if(params->direction) {
            while(PIDs::Localizer->getPos().y < params->target) {
                vex::this_thread::sleep_for(5);
            }
        } else{
            while(PIDs::Localizer->getPos().y > params->target) {
                vex::this_thread::sleep_for(5);
            }
        }
    }
    params->piston->set(params->state);
    std::cout << "Piston delay thread finished for target: " << params->target << std::endl;
}

void autonHelpers::LidarReset(lidar xLidar, bool xWall, lidar yLidar, bool yWall, bool debug) {
    const float headingDeg = PIDs::Localizer->getPos().theta;
    const float headingRad = utils::degToRad(headingDeg);
    // X-facing lidar calculations
    const float relThetaX = xLidar.relSensorPos.theta;
    const float relThetaX_rad = utils::degToRad(relThetaX);
    const float xMeasured = xLidar.sensor->objectDistance(vex::inches);
    float xOffset = (xLidar.relSensorPos.x * cos(headingRad)) + (xLidar.relSensorPos.y * sin(headingRad));
    float xRotated = relThetaX+headingDeg;
    while(xRotated < -45) xRotated += 90;
    while(xRotated > 45) xRotated -= 90;
    xOffset = xWall ? -xOffset : xOffset;
    const float xComponent = cos(utils::degToRad(xRotated)) * (xMeasured + xOffset);
    const float estimatedX = (xWall ? 144.0f-xComponent : 0.0f + xComponent);

    const float relThetaY = yLidar.relSensorPos.theta;
    const float relThetaY_rad = utils::degToRad(relThetaY);
    const float yMeasured = yLidar.sensor->objectDistance(vex::inches);
    float yOffset = (yLidar.relSensorPos.y * cos(headingRad)) + (yLidar.relSensorPos.x * sin(headingRad));
    float yRotated = relThetaY+headingDeg;
    while(yRotated < -45) yRotated += 90;
    while(yRotated > 45) yRotated -= 90;
    yOffset = yWall ? -yOffset : yOffset;
    const float yComponent = cos(utils::degToRad(yRotated)) * (yMeasured - yOffset);
    const float estimatedY = (yWall ? 144.0f - yComponent : 0.0f + yComponent);

    if (debug){

        std::cout << "=====Lidar Reset=====" << std::endl;
        std::cout << "headingDeg: " << headingDeg << ", headingRad: " << headingRad << std::endl;
        std::cout << "xVals: " << std::endl;
        std::cout << "relThetaX: " << relThetaX << ", relThetaX_rad: " << relThetaX_rad << std::endl;
        std::cout << "xMeasured: " << xMeasured << ", xOffset: " << xOffset << std::endl;
        std::cout << "xRotated: " << xRotated << ", xComponent: " << xComponent << std::endl;
        std::cout << "estimatedX: " << estimatedX << std::endl;
        std::cout << "yVals: " << std::endl;
        std::cout << "relThetaY: " << relThetaY << ", relThetaY_rad: " << relThetaY_rad << std::endl;
        std::cout << "yMeasured: " << yMeasured << ", yOffset: " << yOffset << std::endl;
        std::cout << "yRotated: " << yRotated << ", yComponent: " << yComponent << std::endl;
        std::cout << "estimatedY: " << estimatedY << std::endl;
        std::cout << "=====================" << std::endl;
    }

    PIDs::Localizer->setPos({estimatedX, estimatedY, headingDeg});
    while(PIDs::Localizer->currentPosMutex.try_lock() == false) {
        vex::this_thread::sleep_for(5);
    }
    PIDs::Localizer->currentPosMutex.unlock();
    vex::task::sleep(100);
}

Pose2d autonHelpers::LidarPoint(lidar xLidar, bool xWall, lidar yLidar, bool yWall, bool debug){
    const float headingDeg = PIDs::Localizer->getPos().theta;
    const float headingRad = utils::degToRad(headingDeg);
    // X-facing lidar calculations
    const float relThetaX = xLidar.relSensorPos.theta;
    const float relThetaX_rad = utils::degToRad(relThetaX);
    const float xMeasured = xLidar.sensor->objectDistance(vex::inches);
    const float xOffsetXcomp = xLidar.relSensorPos.x * cos(headingRad);
    const float xOffsetYcomp = xLidar.relSensorPos.y * sin(headingRad);
    const float xOffset = xOffsetXcomp-xOffsetYcomp;
    float xRotated = relThetaX+headingDeg;
    while(xRotated < -45) xRotated += 90;
    while(xRotated > 45) xRotated -= 90;
    const float xOffsetGlobal = xWall ? xOffset : -xOffset;
    const float xComponent = cos(utils::degToRad(xRotated)) * (xMeasured + xOffsetGlobal);
    const float estimatedX = (xWall ? 144.0f-xComponent : 0.0f + xComponent);

    const float relThetaY = yLidar.relSensorPos.theta;
    const float relThetaY_rad = utils::degToRad(relThetaY);
    const float yMeasured = yLidar.sensor->objectDistance(vex::inches);
    float yOffset = (yLidar.relSensorPos.y * cos(headingRad)) + (yLidar.relSensorPos.x * sin(headingRad));
    float yRotated = relThetaY+headingDeg;
    while(yRotated < -45) yRotated += 90;
    while(yRotated > 45) yRotated -= 90;
    yOffset = yWall ? -yOffset : yOffset;
    const float yComponent = cos(utils::degToRad(yRotated)) * (yMeasured - yOffset);
    const float estimatedY = (yWall ? 144.0f - yComponent : 0.0f + yComponent);

    if (debug){

        std::cout << "=====Lidar Reset=====" << std::endl;
        std::cout << "headingDeg: " << headingDeg << ", headingRad: " << headingRad << std::endl;
        std::cout << "xVals: " << std::endl;
        std::cout << "relThetaX: " << relThetaX << ", relThetaX_rad: " << relThetaX_rad << std::endl;
        std::cout << "xMeasured: " << xMeasured << ", xOffset: " << xOffset << std::endl;
        std::cout << "xRotated: " << xRotated << ", xComponent: " << xComponent << std::endl;
        std::cout << "estimatedX: " << estimatedX <<  ", xOffsetGlobal: " << xOffsetGlobal << std::endl;
        std::cout << "xOffsetXComp: " << xOffsetXcomp << ", xOffsetYComp: " << xOffsetYcomp << std::endl;
        std::cout << "yVals: " << std::endl;
        std::cout << "relThetaY: " << relThetaY << ", relThetaY_rad: " << relThetaY_rad << std::endl;
        std::cout << "yMeasured: " << yMeasured << ", yOffset: " << yOffset << std::endl;
        std::cout << "yRotated: " << yRotated << ", yComponent: " << yComponent << std::endl;
        std::cout << "estimatedY: " << estimatedY << std::endl;
        std::cout << "=====================" << std::endl;
    }
    return Pose2d(estimatedX,estimatedY,headingDeg);
}


void autonHelpers::singleWallLidarReset(lidar Lidar, bool xory, bool wall, bool debug){
    const float headingDeg = PIDs::Localizer->getPos().theta;
    const float headingRad = utils::degToRad(headingDeg);
    if(xory){
        const float relThetaX = Lidar.relSensorPos.theta;
        const float relThetaX_rad = utils::degToRad(relThetaX);
        const float xMeasured = Lidar.sensor->objectDistance(vex::inches);
        float xOffset = (Lidar.relSensorPos.x * cos(headingRad)) + (Lidar.relSensorPos.y * sin(headingRad));
        float xRotated = relThetaX+headingDeg;
        while(xRotated < -45) xRotated += 90;
        while(xRotated > 45) xRotated -= 90;
        const float xComponent = cos(utils::degToRad(xRotated)) * (xMeasured + xOffset);
        const float estimated = (wall ? 144.0f-xComponent : 0.0f + xComponent);
        PIDs::Localizer->setPos({estimated, PIDs::Localizer->getPos().y, headingDeg});
    }
    else{
        const float relThetaY = Lidar.relSensorPos.theta;
        const float relThetaY_rad = utils::degToRad(relThetaY);
        const float yMeasured = Lidar.sensor->objectDistance(vex::inches);
        float yOffset = (Lidar.relSensorPos.y * cos(headingRad)) + (Lidar.relSensorPos.x * sin(headingRad));
        float yRotated = relThetaY+headingDeg;
        while(yRotated < -45) yRotated += 90;
        while(yRotated > 45) yRotated -= 90;
        const float yComponent = cos(utils::degToRad(yRotated)) * (yMeasured - yOffset);
        const float estimated = (wall ? 144.0f - yComponent : 0.0f + yComponent);
        PIDs::Localizer->setPos({PIDs::Localizer->getPos().x, estimated, headingDeg});
    }
    while(PIDs::Localizer->currentPosMutex.try_lock() == false) {
        vex::this_thread::sleep_for(5);
    }
    PIDs::Localizer->currentPosMutex.unlock();
    vex::task::sleep(100);

}

void autonHelpers::barrierFullCross(){
    IntakeManager.intakeSet = 0;
    PIDs::leftDrive->spin(vex::fwd, 8, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 8, vex::volt);
    vex::task::sleep(125);
    while(PIDs::imu->roll(vex::degrees) > -5) vex::task::sleep(5);
    std::cout << "Roll: " << PIDs::imu->roll(vex::degrees) << std::endl;
    vex::task::sleep(75);
    while(PIDs::imu->roll(vex::degrees) < 1) vex::task::sleep(5);
    std::cout << "Roll: " << PIDs::imu->roll(vex::degrees) << std::endl;
    PIDs::leftDrive->spin(vex::fwd, 12, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 12, vex::volt);
    while(PIDs::imu->roll(vex::degrees) > 0) vex::task::sleep(5);
    std::cout << "Roll: " << PIDs::imu->roll(vex::degrees) << std::endl;
    while(PIDs::imu->roll(vex::degrees) > -5) vex::task::sleep(5);
    std::cout << "Roll: " << PIDs::imu->roll(vex::degrees) << std::endl;
    while(PIDs::imu->roll(vex::degrees) < -1) vex::task::sleep(5);
    std::cout << "Roll: " << PIDs::imu->roll(vex::degrees) << std::endl;
    while(PIDs::imu->roll(vex::degrees) > 1) vex::task::sleep(5);
    std::cout << "Roll: " << PIDs::imu->roll(vex::degrees) << std::endl;
    PIDs::leftDrive->stop(vex::brakeType::hold);
    PIDs::rightDrive->stop(vex::brakeType::hold);
    vex::task::sleep(250);
    tongue.set(false);
    PIDs::leftDrive->spin(vex::fwd, 12, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 12, vex::volt);
    vex::task::sleep(550);
    PIDs::leftDrive->stop(vex::brakeType::hold);
    PIDs::rightDrive->stop(vex::brakeType::hold);
}