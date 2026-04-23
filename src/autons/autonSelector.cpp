#include "autons/autonSelector.h"

std::vector<std::string> splitBySpaceRegex(const std::string& input) {
    std::regex space_regex("\\s+"); 
    std::sregex_token_iterator it(input.begin(), input.end(), space_regex, -1);
    std::sregex_token_iterator end;
    std::vector<std::string> tokens(it, end);
    return tokens;
}

//modify text wrapping to wrap at the spaces
void autonSelector::drawButton(float x, float y, const char* label, const char* color) {
    Brain->Screen.setPenColor(black);
    Brain->Screen.setFillColor(color);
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
        int charsInLine = lines[i].length();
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

void autonSelector::drawButtons(int selectedIndex) {
    Brain->Screen.clearScreen(teamColor ? red : blue);
    Brain->Screen.setFont(vex::fontType::mono20);
    for(int i = 0; i < 7; i++) {
        float x = ((i % buttonCols) * (buttonSize + gap)) + gap;
        float y = (floor(i / buttonCols) * (buttonSize + gap)) + gap;
        drawButton(x, y, i < autonCount ? autonLabels[i] : (char *)" ", (i == selectedIndex) ? green : grey);
    }
    drawButton(3 * (buttonSize + gap) + gap, buttonSize + (gap * 2), (teamColor ? "Blue" : "Red"), (teamColor ? blue : red));
}

void autonSelector::runSelector() {
    Brain->Screen.clearScreen(red);
    selecting = true;
    Brain->Screen.setFont(vex::fontType::mono20);
    drawButtons(autonChoice);
    int x;
    int y;
    float bx;
    float by;
    bool buttonFound = false;
    while(selecting) {
        if(Brain->Screen.pressing()) {
            x = Brain->Screen.xPosition();
            y = Brain->Screen.yPosition();
            buttonFound = false;
            for(int i = 0; i < 7; i++) {
                bx = (i % buttonCols) * (buttonSize + gap) + gap;
                by = floor(i / buttonCols) * (buttonSize + gap) + gap;
                if(x >= bx && x <= bx + buttonSize && y >= by && y <= by + buttonSize) {
                    autonChoice = i;
                    drawButtons(i);
                    buttonFound = true;
                    break;
                }
            }
            if(!buttonFound && x >= (buttonCols-1) * (buttonSize + gap) + gap && x <= buttonCols * (buttonSize + gap) && y >= buttonSize + (gap * 2) && y <= (buttonSize + gap)*2) {
                teamColor = !teamColor;
                drawButtons(autonChoice);
            }
            while(Brain->Screen.pressing()) {
                vex::this_thread::sleep_for(20);
            }
        }
        vex::this_thread::sleep_for(20);
    }
    // Save after selection is complete
    Brain->SDcard.savefile("lastAuton.txt", (uint8_t *)&autonChoice, sizeof(autonChoice));
    Brain->SDcard.savefile("teamColor.txt", (uint8_t *)&teamColor, sizeof(teamColor));
}