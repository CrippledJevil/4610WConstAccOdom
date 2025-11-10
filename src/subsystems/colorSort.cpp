#include "subsystems/colorSort.h"

void colorSort::startDetecting(){
    sorting = true;
    colorSortThread = new vex::thread(colorSorting, this);
}

void colorSort::stopDetecting(){
    sorting = false;
    colorSortThread->join();
    delete colorSortThread;
}

bool colorSort::isBlue(){
    return blue;
}

bool colorSort::isRed(){
    return red;
}

void colorSort::colorSorting(void* params){
    colorSort* This = static_cast<colorSort*>(params);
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