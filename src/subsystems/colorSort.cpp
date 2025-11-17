#include "subsystems/colorSort.h"

void colorSorter::startDetecting(){
    sorting = true;
    colorSensor->setLight(vex::ledState::on);
    colorSensor->setLightPower(100, vex::percentUnits::pct);
    colorSortThread = new vex::thread(colorSorting, this);
}

void colorSorter::stopDetecting(){
    sorting = false;
    colorSortThread->join();
    delete colorSortThread;
}

bool colorSorter::isBlue(){
    return blue;
}

bool colorSorter::isRed(){
    return red;
}

void colorSorter::colorSorting(void* params){
    colorSorter* This = static_cast<colorSorter*>(params);
    while(This->sorting){
        int hue = This->colorSensor->hue();
        if(hue >= This->minBlue && hue <= This->maxBlue){
            This->blue = true;
            This->red = false;
        } else if (hue >= This->minRed && hue <= This->maxRed){
            This->red = true;
            This->blue = false;
        } else {
            This->blue = false;
            This->red = false;
        }
        vex::this_thread::sleep_for(5);
    }
}