#pragma once
#include "vex.h"
#include <cmath>
#include <regex>
#include <string>
#include <iostream>
class autonSelector {
    public:
        vex::brain* Brain;
        bool teamColor = true;
        const char* red = "#FF4444";
        const char* blue = "#4444FF";
        const char* grey = "#808080";
        const char* white = "#FFFFFF";
        const char* black = "#000000";
        const char* green = "#44FF44";
        const int buttonSize = 100;
        const int buttonCols = 4;
        const int gap = std::floor(480 - (buttonCols * buttonSize) / (buttonCols + 1));
        char** autonLabels;
        bool selecting = true;
        void (**autons)(bool);
        autonSelector(vex::brain* b, char** labels, void (**autons)(bool), int count = 8) : 
            Brain(b), 
            autonLabels(labels),
            autons(autons),
            autonCount(count),
            autonChoice(-1)
            {};
        void runSelector();
        void drawButton(float x, float y, const char* label, const char* color);
        void stopSelector();
        void runAuton();
        void drawButtons(int selectedIndex);
        int autonCount;
        int autonChoice = 0;
};