#include "autonSelector.h"

void autonSelector::drawButton(float x, float y, char* label, bool selected) {
    Brain->Screen.setPenColor(black);
    Brain->Screen.setFillColor(selected ? green : grey);
    Brain->Screen.drawRectangle(x, y, 100, 100);
    Brain->Screen.setPenColor(white);
    float length = strlen(label);
    float charWidth = 20*0.6;
    int charsPerLine = floor(100/charWidth);
    int lines = ceil(length/(float)charsPerLine);
    for(int i = 0; i < lines; i++) {
        if(i==lines-1){
            //center align last line
            int charsInLastLine = length - (lines-1)*charsPerLine;
            float offset = (100 - charsInLastLine*charWidth)/2;
            Brain->Screen.printAt(x + offset, y + 10 + i * 20, label + i * charsPerLine);
            break;
        }
        Brain->Screen.printAt(x + 10, y + 10 + i * 20, label + i * charsPerLine);
    }
}

void autonSelector::stopSelector() {
    selecting = false;
}

void autonSelector::runAuton() {
    autons[autonChoice](teamColor);
}

void autonSelector::runSelector() {
    Brain->Screen.clearScreen(teamColor ? red : blue);
    Brain->Screen.setFont(vex::fontType::mono20);
    for(int i = 0; i < 8; i++) {
        float x = (i % 4) * (100 + gap) + gap;
        float y = floor(i / 4) * (100 + gap) + gap;
        drawButton(x, y, autonLabels[i]);
    }
    while(selecting) {
        int x;
        int y;
        float bx;
        float by;
        bool buttonFound = false;
        if(Brain->Screen.pressing()) {
            x = Brain->Screen.xPosition();
            y = Brain->Screen.yPosition();
            buttonFound = false;
            for(int i = 0; i < 7; i++) {
                bx = (i % 4) * (100 + gap) + gap;
                by = floor(i / 4) * (100 + gap) + gap;
                if(x >= bx && x <= bx + 100 && y >= by && y <= by + 100) {
                    autonChoice = i;
                    drawButton(bx, by, autonLabels[i], true);
                    buttonFound = true;
                    break;
                }
            }
            if(!buttonFound) {
                bx = (3 % 4) * (100 + gap) + gap;
                by = floor(3 / 4) * (100 + gap) + gap;
                if(x >= bx && x <= bx + 100 && y >= by && y <= by + 100) {
                    buttonFound = true;
                    teamColor = !teamColor;
                    Brain->Screen.clearScreen(teamColor ? red : blue);
                    for(int i = 0; i < 8; i++) {
                        float x = (i % 4) * (100 + gap) + gap;
                        float y = floor(i / 4) * (100 + gap) + gap;
                        drawButton(x, y, autonLabels[i], i == autonChoice);
                    }
                    break;
                }
            }
            while(Brain->Screen.pressing()) {
                vex::this_thread::sleep_for(20);
            }
        }
        vex::this_thread::sleep_for(20);
    }
}