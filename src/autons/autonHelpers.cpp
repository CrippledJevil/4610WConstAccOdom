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
    IntakeManager.intakeSet = intakeValues::colorSort;
    vex::wait(postWait, vex::msec);
}

void autonHelpers::pistonDelay(vex::digital_out* piston, float xTarget, bool XorY, bool dir) {
    pistonParams.push_back(pistonDelayParams(piston, xTarget, XorY, dir));
    autonHelperThreads.push_back(vex::thread(pistonDelayThread, &pistonParams.back()));
}

void autonHelpers::pistonDelayThread(void* voidParams) {
    pistonDelayParams* params = static_cast<pistonDelayParams*>(voidParams);
    if(params->XorY) {
        if(params->direction) {
            while(PIDs::Localizer->getPose().x < params->target) {
                vex::this_thread::sleep_for(5);
            }
        } else {
            while(PIDs::Localizer->getPose().x > params->target) {
                vex::this_thread::sleep_for(5);
            }
        }
    } else {
        if(params->direction) {
            while(PIDs::Localizer->getPose().y < params->target) {
                vex::this_thread::sleep_for(5);
            }
        } else{
            while(PIDs::Localizer->getPose().y > params->target) {
                vex::this_thread::sleep_for(100);
            }
        }
    }
    std::cout << "e" << std::endl;
    params->piston->set(!params->piston->value());
}