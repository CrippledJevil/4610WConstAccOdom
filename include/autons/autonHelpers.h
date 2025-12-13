#pragma once
#include "vex.h"
#include <vector>
#include "subsystems/colorSort.h"
#include "subsystems/intakeMgr.h"
#include "config.h"
class autonHelpers {
    public:
        static void loadFromMatchloader(vex::distance* distSensor, float idleDist, colorSorter* sorter, bool color, int timeout, int postWait);
        static void pistonDelay(vex::digital_out* piston, float xTarget, bool XorY, bool dir);
        static colorSorter initSorter(vex::optical* colorSensor, float minB, float maxB, float minR, float maxR);
        static void initLocal(float x, float y, float heading);
    private:
        struct pistonDelayParams {
            vex::digital_out* piston;
            float target;
            bool XorY;
            bool direction;
            pistonDelayParams(vex::digital_out* p, float t, bool XorY, bool dir) : 
                piston(p), 
                target(t), 
                XorY(XorY), 
                direction(dir) {}
        };
        static std::vector<vex::thread> autonHelperThreads;
        static std::vector<pistonDelayParams> pistonParams;
        static void pistonDelayThread(void* params);
};