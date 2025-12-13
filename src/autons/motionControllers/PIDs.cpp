#include "autons/motionControllers/PIDs.h"

namespace PIDs{
    float kP;
    float kI;
    float kD;
    float precision;
    float headingScale;
    float tstoppingTime;


    float tkP;
    float tkI;
    float tkD;
    float tprecision;
    float timeout;
    float stoppingTime;

    float bkP;
    float btKp;
    float minLookahead;
    float maxLookahead;
    float kLook;
    float tStep;

    vex::motor_group* leftDrive;
    vex::motor_group* rightDrive;
    vex::inertial* imu;
    localizer* Localizer;
}

//FIX WRONGWAY CALC
namespace PIDs {

void init(vex::motor_group* left, vex::motor_group* right, vex::inertial* inertialSensor, localizer* loc, float timeoutVal){
    PIDs::leftDrive = left;
    PIDs::rightDrive = right;
    PIDs::imu = inertialSensor;
    PIDs::Localizer = loc;
    PIDs::timeout = timeoutVal;
}

void initDrive(float kp, float ki, float kd, float prec, float stopTime, float headingSc){
    PIDs::kP = kp;
    PIDs::kI = ki;
    PIDs::kD = kd;
    PIDs::precision = prec;
    PIDs::stoppingTime = stopTime;
    PIDs::headingScale = headingSc;
}

void initTurn(float tkp, float tki, float tkd, float tprec, float tstopTime){
    PIDs::tkP = tkp;
    PIDs::tkI = tki;
    PIDs::tkD = tkd;
    PIDs::tprecision = tprec;
    PIDs::tstoppingTime = tstopTime;
}

void initPure(float bkP, float btKp, float minLook, float maxLook, float kLook, float tStep){
    PIDs::bkP = bkP;
    PIDs::btKp = btKp;
    PIDs::minLookahead = minLook;
    PIDs::maxLookahead = maxLook;
    PIDs::kLook = kLook;
    PIDs::tStep = tStep;
}

void driveToPoint(Point2d pos, float minSpeed, float maxSpeed, float tMaxSpeed, float tout, bool final, bool reverse, bool wrongWay, bool debug){
    // Initialize variables outside of loop for performance increase
    Pose2d currentPos = {0, 0, 0};
    float distance = 0;
    float targetAngle = 0;
    float angleError = 0;
    float prevAngleError = angleError;
    float cosA = 0;
    bool wrongWayFlag = wrongWay;
    bool atTarget = false;

    float P = 0;
    float I = 0;
    float D = 0;
    float prevP = 0;
    float driveOut = 0;

    float tP = 0;
    float tI = 0;
    float tD = 0;
    float tprevP = 0;
    float turnOut = 0;

    float signCos = 1.0f;
    float driveSign = 1.0f;

    float atPosTime = 0;
    vex::timer timer;
    timer.reset();
    // Pre-calculate first angle error to avoid D spike on first iteration
    currentPos = PIDs::Localizer->getPose();
    targetAngle = utils::wrapAngle360(utils::angleBetweenPoints(Point2d(currentPos.x, currentPos.y), pos));
    angleError = utils::angleDiff(targetAngle, PIDs::imu->heading());
    if (wrongWay) angleError = angleError > 0 ? angleError - 360.0f : angleError + 360.0f;
    if (reverse) angleError = utils::wrapAngle180(angleError + 180);
    tprevP = angleError;
    while(true){
        // Grab position data and calculate errors
        currentPos = PIDs::Localizer->getPose();
        distance = utils::distanceBetweenPoints(Point2d(currentPos.x, currentPos.y), pos);
        targetAngle = utils::wrapAngle360(utils::angleBetweenPoints(Point2d(currentPos.x, currentPos.y), pos));
        angleError = utils::angleDiff(targetAngle, PIDs::imu->heading());
        if (wrongWay&&prevAngleError*angleError<0) wrongWayFlag = false;
        if (wrongWayFlag) angleError = angleError > 0 ? angleError - 360.0f : angleError + 360.0f;
        prevAngleError = angleError;
        // Account for wrong way turning: force robot to turn the long way to face target
        cosA = cos(utils::degToRad(angleError));
        // Avoid divide-by-zero when cosA ~= 0 and use stable sign for distance
        signCos = (fabsf(cosA) < 1e-6f) ? 1.0f : (cosA / fabs(cosA));
        if(distance<PIDs::precision*PIDs::headingScale) atTarget = true;
        else atTarget = false;
        distance *= signCos;
        // Account for reverse driving
        if (reverse) angleError = utils::wrapAngle180(angleError + 180);
        // Drive PID calculations
        P = distance;
        if (P*prevP < 0) I = 0;
        I += distance;
        D = P-prevP;
        prevP = P;
        driveOut = (P*PIDs::kP) + (I*PIDs::kI) + (D*PIDs::kD);
        //Turn PID calculations
        tP = angleError;
        if (tP*tprevP < 0) tI = 0;
        tI += angleError;
        tD = tP - tprevP;
        tprevP = tP;
        turnOut = (tP*PIDs::tkP) + (tI*PIDs::tkI) + (tD*PIDs::tkD);
        // Clamp outputs
        // Clamp outputs - if absolute drive output is below minSpeed stop unless final
        // NOTE: use fabs so negative (reverse) values won't prematurely break
        if(fabs(driveOut) < minSpeed && !final) break;
        // Avoid division by zero and preserve sign for speed
        driveSign = (fabs(driveOut) < 1e-6f) ? 1.0f : (driveOut / fabs(driveOut));
        driveOut = utils::clamp(fabs(driveOut), minSpeed, maxSpeed) * driveSign;
        turnOut = utils::clamp(turnOut, -tMaxSpeed, tMaxSpeed);
        //scale the driveSpeed by how close we are to the target angle
        driveOut *= fabs(cos(utils::degToRad(angleError)));
        // Check if we are at the location or past the timeout
        if(fabs(distance) < PIDs::precision) atPosTime += 5;
        else atPosTime = 0;
        if(atPosTime > PIDs::stoppingTime||timer.time(vex::msec) > tout) break;
        if(atTarget) turnOut = 0;
        // Set motor voltages
        PIDs::leftDrive->spin(vex::fwd, utils::toVolt(driveOut - turnOut), vex::volt);
        PIDs::rightDrive->spin(vex::fwd, utils::toVolt(driveOut + turnOut), vex::volt);
        if(debug){
            std::cout << "===============================" << std::endl;
            std::cout << "Distance: " << distance << " Drive Output: " << driveOut << " Turn Output: " << turnOut << std::endl;
            std::cout << "Target Angle: " << targetAngle << " Angle Error: " << angleError << std::endl;
            std::cout << "P: " << P << " I: " << I << " D: " << D << std::endl;
            std::cout << "tP: " << tP << " tI: " << tI << " tD: " << tD << std::endl;
            std::cout << "Current Position: X: " << currentPos.x << " Y: " << currentPos.y << std::endl;
        }
        vex::this_thread::sleep_for(5);
    }
    std::cout << "Final Position: X: " << currentPos.x << " Y: " << currentPos.y << std::endl;
    if (final){
        PIDs::leftDrive->stop();
        PIDs::rightDrive->stop();
    }
}
void turnToAngle(float angle, float minSpeed, float maxSpeed, float tout, bool final, bool wrongWay, bool debug){
    // Initialize variables outside of loop for performance increase
    Pose2d currentPos = PIDs::Localizer->getPose();
    float targetAngle = angle;
    float angleError = 0;

    float tP = 0;
    float tI = 0;
    float tD = 0;
    float tprevP = 0;
    float turnOut = 0;
    float atPosTime = 0;
    vex::timer timer;
    timer.reset();
    while (true){
        // Grab position data and calculate errors
        currentPos = PIDs::Localizer->getPose();
        targetAngle = angle;
        angleError = utils::angleDiff(targetAngle, PIDs::imu->heading());
        // Account for wrong way turning: force robot to turn the long way to face target
        if (wrongWay) angleError = angleError > 0 ? angleError - 360.0f : angleError + 360.0f;
        // Turn PID calculations
        tP = angleError;
        if (tP*tprevP < 0) tI = 0;
        tI += angleError;
        tD = tP - tprevP;
        tprevP = tP;
        turnOut = (tP*PIDs::tkP) + (tI*PIDs::tkI) + (tD*PIDs::tkD);
        // Clamp outputs
        turnOut = utils::clamp(turnOut, -maxSpeed, maxSpeed);
        if(fabs(turnOut) < minSpeed&&!final) break;
        if(fabs(angleError) < PIDs::tprecision) atPosTime += 5;
        else atPosTime = 0;
        // Check if we are at the location or past the timeout
        if(atPosTime > PIDs::tstoppingTime||timer.time(vex::msec) > tout) break;
        // Set motor voltages
        PIDs::leftDrive->spin(vex::fwd, utils::toVolt(-turnOut), vex::volt);
        PIDs::rightDrive->spin(vex::fwd, utils::toVolt(turnOut), vex::volt);
        vex::this_thread::sleep_for(5);
    }
    if (final){
        PIDs::leftDrive->stop();
        PIDs::rightDrive->stop();
    }
    std::cout << "Final Angle: " << PIDs::imu->heading() << std::endl;
}
void turnToPoint(Point2d pos, float minSpeed, float maxSpeed, float tout, bool final, bool wrongWay, bool debug){
        // Initialize variables outside of loop for performance increase
    Pose2d currentPos = PIDs::Localizer->getPose();
    float targetAngle = 0;
    float angleError = 0;

    float tP = 0;
    float tI = 0;
    float tD = 0;
    float tprevP = 0;
    float turnOut = 0;

    vex::timer timer;
    timer.reset();
    while (true){
        // Grab position data and calculate errors
        currentPos = PIDs::Localizer->getPose();
        targetAngle = utils::angleBetweenPoints(currentPos, pos);
        angleError = utils::angleDiff(targetAngle, PIDs::imu->heading());
        // Account for wrong way turning: force robot to turn the long way to face target
        if (wrongWay) angleError = angleError > 0 ? angleError - 360.0f : angleError + 360.0f;
        // Turn PID calculations
        tP = angleError;
        if (tP*tprevP < 0) tI = 0;
        tI += angleError;
        tD = tP - tprevP;
        tprevP = tP;
        turnOut = (tP*PIDs::tkP) + (tI*PIDs::tkI) + (tD*PIDs::tkD);
        // Clamp outputs
        turnOut = utils::clamp(turnOut, -maxSpeed, maxSpeed);
        if(fabs(turnOut) < minSpeed&&!final) break;
        // Check if we are at the location or past the timeout
        if(fabs(angleError) < PIDs::tprecision||timer.time(vex::msec) > tout) break;
        // Set motor voltages
        PIDs::leftDrive->spin(vex::fwd, utils::toVolt(-turnOut), vex::volt);
        PIDs::rightDrive->spin(vex::fwd, utils::toVolt(turnOut), vex::volt);
        if(debug){
            std::cout << "===============================" << std::endl;
            std::cout << "Current Angle: " << PIDs::imu->heading() << " Target Angle: " << targetAngle << " Angle Error: " << angleError << std::endl;
            std::cout << "Current Position: X: " << currentPos.x << " Y: " << currentPos.y << std::endl;
            std::cout << "Target Position: X: " << pos.x << " Y: " << pos.y << std::endl;
            std::cout << "tP: " << tP << " tI: " << tI << " tD: " << tD << std::endl;
            std::cout << "Turn Output: " << turnOut << std::endl;
        }
        vex::this_thread::sleep_for(5);
    }
    if (final){
        PIDs::leftDrive->stop();
        PIDs::rightDrive->stop();
    }
}
}