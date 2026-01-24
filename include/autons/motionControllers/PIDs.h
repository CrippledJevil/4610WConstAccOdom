#pragma once
#include "vex.h"
#include "autons/localizer/odom.h"
#include <iostream>
#include <vector>
namespace PIDs{
    extern float kP;
    extern float kI;
    extern float kD;
    extern float precision;
    extern float timeout;
    extern float stoppingTime;
    extern float headingScale;

    extern float tkP;
    extern float tkI;
    extern float tkD;
    extern float tprecision;
    extern float tstoppingTime;

    extern float bkP;
    extern float btKp;
    extern float minLookahead;
    extern float maxLookahead;
    extern float kLook;
    extern float maxt;
    extern float tStep;

    extern vex::motor_group* leftDrive;
    extern vex::motor_group* rightDrive;
    extern vex::inertial* imu;
    extern odom* Localizer;

    void init(vex::motor_group* left, vex::motor_group* right, vex::inertial* inertialSensor, odom* loc, float timeoutVal);
    void initDrive(float kp, float ki, float kd, float precision, float stoppingTime, float headingScale);
    void initTurn(float tkp, float tki, float tkd, float tprecision, float tstoppingTime);
    void initPure(float bkP, float btKp, float minLook, float maxLook, float kLook, float tStep, float maxt);
    void driveToPoint(Point2d pos, float minSpeed, float maxSpeed, float tMaxSpeed, float tout = timeout, bool final = false, bool reverse = false, bool debug = false);
    void turnToAngle(float angle, float minSpeed, float maxSpeed, float tout = timeout, bool final = false, bool wrongWay = false, bool debug = false);
    void turnToPoint(Point2d pos, float minSpeed, float maxSpeed, float tout = timeout, bool final = false, bool wrongWay = false, bool debug = false);
    void followBezier(Point2d* Path, float minSpeed, float maxSpeed, float tMaxSpeed, float tout, float tMax = maxt, float tMin = 1.0, float minLook = minLookahead, float maxLook = maxLookahead, float kLookAhead = kLook, bool final = false, bool reverse = false, bool debug = false);
}