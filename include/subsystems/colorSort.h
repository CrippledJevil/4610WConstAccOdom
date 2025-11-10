#pragma once
#include "vex.h"

class colorSort{
    public:
    vex::optical* colorSensor;
    int minBlue;
    int maxBlue;
    int minRed;
    int maxRed;
    bool sorting = false;
    bool blue = false;
    bool red = false;
    vex::thread* colorSortThread;
    colorSort(vex::optical* sensor, int minB, int maxB, int minR, int maxR):
        colorSensor(sensor),
        minBlue(minB),
        maxBlue(maxB),
        minRed(minR),
        maxRed(maxR)
        {};
    void startDetecting();
    void stopDetecting();
    static void colorSorting(void* params);
    bool isBlue();
    bool isRed();
};