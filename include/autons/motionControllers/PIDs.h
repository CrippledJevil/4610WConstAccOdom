#pragma once
#include "vex.h"
#include "autons/localizer/localizer.h"
#include <vector>
namespace PIDs{
    extern float kP;
    extern float kI;
    extern float kD;
    extern float tkP;
    extern float tkI;
    extern float tkD;
    extern float precision;
    extern float tprecision;
    extern float timeout;
    extern vex::motor_group* leftDrive;
    extern vex::motor_group* rightDrive;
    extern vex::inertial* imu;
    extern localizer* Localizer;
    void init(float kp, float ki, float kd, vex::motor_group* left, vex::motor_group* right, vex::inertial* inertialSensor, localizer* loc);
    void driveToPoint(Point2d pos, float minSpeed, float maxSpeed, float tMaxSpeed, float tout = timeout, bool final = false, bool reverse = false, bool wrongWay = false);
    void turnToAngle(float angle, float minSpeed, float maxSpeed, float tout = timeout, bool final = false, bool wrongWay = false);
    void turnToPoint(Point2d pos, float minSpeed, float maxSpeed, float tout = timeout, bool final = false, bool wrongWay = false);
    void purePursuit(std::vector<Point2d> path, float minSpeed, float maxSpeed, float tout = timeout, bool final = false, bool reverse = false, bool wrongWay = false);
    Point2d calcLookAheadPoint(Pose2d currentPos, std::vector<Point2d> path);
}