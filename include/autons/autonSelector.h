#pragma once
#include "vex.h"
#include <cmath>
#include <regex>
#include <string>
#include <iostream>
class autonSelector {
    public:
        vex::brain* Brain;
        int autonChoice = 0;
        bool teamColor = true;
        const char* red = "#FF4444";
        const char* blue = "#4444FF";
        const char* grey = "#808080";
        const char* white = "#FFFFFF";
        const char* black = "#000000";
        const char* green = "#44FF44";
        const int gap = 16;
        char** autonLabels;
        bool selecting = true;
        void (**autons)(bool);
        autonSelector(vex::brain* b, char** labels, void (**autons)(bool), int count = 8) : 
            Brain(b), 
            autonLabels(labels),
            autons(autons),
            autonCount(count)
            {};
        void runSelector();
        void drawButton(float x, float y, const char* label, bool selected = false);
        void stopSelector();
        void runAuton();
        int autonCount;
};