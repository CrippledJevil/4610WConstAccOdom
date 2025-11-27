#include "autons/autonSelector.h"

std::vector<std::string> splitBySpaceRegex(const std::string& input) {
    std::regex space_regex("\\s+"); 
    std::sregex_token_iterator it(input.begin(), input.end(), space_regex, -1);
    std::sregex_token_iterator end;
    std::vector<std::string> tokens(it, end);

    return tokens;
}

//modify text wrapping to wrap at the spaces
void autonSelector::drawButton(float x, float y, const char* label, bool selected) {
    Brain->Screen.setPenColor(black);
    Brain->Screen.setFillColor(selected ? green : grey);
    Brain->Screen.drawRectangle(x, y, 100, 100);
    const float charWidth = 10;
    const int charsPerLine = floor(100/charWidth)-1;
    // int lines = ceil(length/(float)charsPerLine);
    std::string labelStr(label);
    std::vector<std::string> words = splitBySpaceRegex(labelStr);
    std::vector<std::string> lines;
    for(int i = 0; i < words.size(); i++) {
        if(lines.empty() || lines.back().length() + words[i].length() + 1 > charsPerLine) lines.push_back(words[i]);
        else lines.back() += " " + words[i];
    }
    for (int i = 0; i < (int)lines.size(); i++) {
        // center this specific line within the 100px button width
        int charsInLine = (int)lines[i].length();
        float offset = (100.0f - (charsInLine * charWidth)) / 2.0f;
        Brain->Screen.printAt(x + offset, y + ((i + 1) * 20), lines[i].c_str());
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
    for(int i = 0; i < 7; i++) {
        float x = (i % 4) * (100 + gap) + gap;
        float y = floor(i / 4) * (100 + gap) + gap;
        drawButton(x, y, i < autonCount ? autonLabels[i] : (char *)" ");
    }
    drawButton((7 % 4) * (100 + gap) + gap, floor(7 / 4) * (100 + gap) + gap, (teamColor ? "Blue" : "Red"));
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
                    drawButton((autonChoice % 4) * (100 + gap) + gap, floor(autonChoice / 4) * (100 + gap) + gap, autonChoice < autonCount ? autonLabels[autonChoice] : (char *)" ", false);
                    autonChoice = i;
                    drawButton(bx, by, i < autonCount ? autonLabels[i] : (char *)" ", true);
                    // std::cout << "Selected Auton: " << autonLabels[autonChoice] << std::endl;
                    buttonFound = true;
                    break;
                }
            }
            if(!buttonFound) {
                bx = (7 % 4) * (100 + gap) + gap;
                by = floor(7 / 4) * (100 + gap) + gap;
                if(x >= bx && x <= bx + 100 && y >= by && y <= by + 100) {
                    buttonFound = true;
                    teamColor = !teamColor;
                    Brain->Screen.clearScreen(teamColor ? red : blue);
                    for(int i = 0; i < 7; i++) {
                        float x = (i % 4) * (100 + gap) + gap;
                        float y = floor(i / 4) * (100 + gap) + gap;
                        drawButton(x, y, i < autonCount ? autonLabels[i] : (char *)" ", i == autonChoice);
                        // std::cout << "Color: " << (teamColor ? "red" : "blue") << std::endl;
                    }    drawButton((7 % 4) * (100 + gap) + gap, floor(7 / 4) * (100 + gap) + gap, (teamColor ? "Blue" : "Red"));
                drawButton((7 % 4) * (100 + gap) + gap, floor(7 / 4) * (100 + gap) + gap, (teamColor ? "Blue" : "Red"));
                }
            }
            while(Brain->Screen.pressing()) {
                vex::this_thread::sleep_for(20);
            }
        }
        vex::this_thread::sleep_for(20);
    }
}