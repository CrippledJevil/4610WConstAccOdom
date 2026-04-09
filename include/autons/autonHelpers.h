#pragma once
#include "vex.h"
#include <vector>
#include "subsystems/colorSort.h"
#include "subsystems/intakeMgr.h"
#include "config.h"
class autonHelpers {
    public:
            struct pistonDelayParams {
            vex::digital_out* piston;
            float target;
            bool XorY;
            bool direction;
            bool state;
            pistonDelayParams(vex::digital_out* p, float t, bool XorY, bool dir, bool state) : 
                piston(p), 
                target(t), 
                XorY(XorY), 
                direction(dir),
                state(state) {}
        };
        static void loadFromMatchloader(vex::distance* distSensor, float idleDist, colorSorter* sorter, bool color, int timeout, int postWait);
        static void pistonDelay(vex::digital_out* piston, float xTarget, bool XorY, bool dir, bool state);
        static colorSorter initSorter(vex::optical* colorSensor, float minB, float maxB, float minR, float maxR);
        static void initLocal(float x, float y, float heading);
        static void LidarReset(lidar xLidar, bool xWall, lidar yLidar, bool yWall, bool debug);
        static Pose2d LidarPoint(lidar xLidar, bool xWall, lidar yLidar, bool yWall, bool debug);
        static void singleWallLidarReset(lidar Lidar, bool xory, bool wall, bool debug);
        static void barrierFullCross();
        static void allocateMem(int a);
        static std::vector<vex::thread> autonHelperThreads;
        static std::vector<pistonDelayParams> pistonParams;
    private:
        static void pistonDelayThread(void* params);
};