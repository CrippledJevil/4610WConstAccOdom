#include "vex.h"

struct Point2d{
    float x;
    float y;
    Point2d(float xpos, float ypos) :
        x(xpos),
        y(ypos)
        {};
    Point2d() :
        x(0),
        y(0)
        {};
};

struct Pose2d{
    float x;
    float y;
    float theta;
    Pose2d(float xpos, float ypos, float thetapos) :
        x(xpos),
        y(ypos),
        theta(thetapos)
        {};
    Pose2d() :
        x(0),
        y(0),
        theta(0)
        {};
};