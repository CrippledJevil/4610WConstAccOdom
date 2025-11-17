#pragma once
#include "vex.h"
#include "autons/localizer/localizer.h"
#include <vector>
namespace PIDs{
    float kP;
    float kI;
    float kD;
    float tkP;
    float tkI;
    float tkD;
    float precision;
    float tprecision;
    float timeout;
    vex::motor_group* leftDrive;
    vex::motor_group* rightDrive;
    vex::inertial* imu;
    localizer* Localizer;
    void init(float kp, float ki, float kd, vex::motor_group* left, vex::motor_group* right, vex::inertial* inertialSensor, localizer* loc);
    void driveToPoint(Point2d pos, float minSpeed, float maxSpeed, float tMaxSpeed, float tout = timeout, bool final = false, bool reverse = false, bool wrongWay = false);
    void turnToAngle(float angle, float minSpeed, float maxSpeed, float tout = timeout, bool final = false, bool wrongWay = false);
    void turnToPoint(Point2d pos, float minSpeed, float maxSpeed, float tout = timeout, bool final = false, bool wrongWay = false);
    void purePursuit(std::vector<Point2d> path, float minSpeed, float maxSpeed, float tout = timeout, bool final = false, bool wrongWay = false);
}