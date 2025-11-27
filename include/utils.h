#pragma once
#include "vex.h"

struct Pose2d;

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
    Point2d(const Pose2d& pose);
    Point2d operator+(const Point2d& other) const {
        return Point2d(x + other.x, y + other.y);
    }
    Point2d operator-(const Point2d& other) const {
        return Point2d(x - other.x, y - other.y);
    }
    bool operator==(const Point2d& other) const {
        return (x == other.x) && (y == other.y);
    }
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
    Pose2d(const Point2d& point);
    Pose2d(const Point2d& point, float thetapos);
    Pose2d operator+(const Pose2d& other){
        return Pose2d(x + other.x, y + other.y, theta + other.theta);
    }
    Pose2d operator-(const Pose2d& other){
        return Pose2d(x - other.x, y - other.y, theta - other.theta);
    }
    bool operator!=(const Pose2d& other){
        return (x != other.x) || (y != other.y) || (theta != other.theta);
    }
    bool operator==(const Pose2d& other){
        return (x == other.x) && (y == other.y) && (theta == other.theta);
    }
};

inline Point2d::Point2d(const Pose2d& pose) :
    x(pose.x),
    y(pose.y)
    {}

inline Pose2d::Pose2d(const Point2d& point) :
    x(point.x),
    y(point.y),
    theta(0)
    {}

inline Pose2d::Pose2d(const Point2d& point, float thetapos) :
    x(point.x),
    y(point.y),
    theta(thetapos)
    {}

class utils {
    public:
        static float degToRad(float deg);
        static float radToDeg(float rad);
        static float wrapAngle180(float angle);
        static float wrapAngle360(float angle);
        static float distanceBetweenPoints(Point2d p1, Point2d p2);
        static float clamp(float val, float min, float max);
        static float angleBetweenPoints(Point2d p1, Point2d p2);
        static float toVolt(float percent);
        static float toPercent(float volt);
        static float angleDiff(float angle1, float angle2);
        static float mmToInches(float mm);
        static float inchesToMm(float inches);
        static float evilahhericlerp(float a, float b, float t);
};
