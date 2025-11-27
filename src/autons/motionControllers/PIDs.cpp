#include "autons/motionControllers/PIDs.h"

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
}

//FIX WRONGWAY CALC
namespace PIDs {
void init(float kp, float ki, float kd, float precision, float tkp, float tki, float tkd, float tprecision, vex::motor_group* left, vex::motor_group* right, vex::inertial* inertialSensor, localizer* loc){
    PIDs::kP = kp;
    PIDs::kI = ki;
    PIDs::kD = kd;
    PIDs::tkP = tkp;
    PIDs::tkI = tki;
    PIDs::tkD = tkd;
    PIDs::leftDrive = left;
    PIDs::rightDrive = right;
    PIDs::imu = inertialSensor;
    PIDs::Localizer = loc;
}
void driveToPoint(Point2d pos, float minSpeed, float maxSpeed, float tMaxSpeed, float tout, bool final, bool reverse, bool wrongWay){
    // Initialize variables outside of loop for performance increase
    Pose2d currentPos = {0, 0, 0};
    float distance = 0;
    float targetAngle = 0;
    float angleError = 0;
    float prevAngleError = angleError;
    float cosA = 0;
    bool wrongWayFlag = wrongWay;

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

    vex::timer timer;
    timer.reset();
    while(true){
        // Grab position data and calculate errors
        currentPos = PIDs::Localizer->getPose();
        distance = utils::distanceBetweenPoints(Point2d(currentPos.x, currentPos.y), pos);
        targetAngle = utils::angleBetweenPoints(Point2d(currentPos.x, currentPos.y), pos);
        angleError = utils::angleDiff(targetAngle, PIDs::imu->heading());
        if (wrongWay&&prevAngleError*angleError<0) wrongWayFlag = false;
        if (wrongWayFlag) angleError = angleError > 0 ? angleError - 360.0f : angleError + 360.0f;
        prevAngleError = angleError;
        // Account for wrong way turning: force robot to turn the long way to face target
        cosA = cos(utils::degToRad(angleError));
        distance *= (cosA/fabs(cosA));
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
        if(driveOut < minSpeed&&!final) break;
        driveOut = utils::clamp(fabs(driveOut), minSpeed, maxSpeed)*(driveOut/fabs(driveOut));
        turnOut = utils::clamp(turnOut, -tMaxSpeed, tMaxSpeed);
        //scale the driveSpeed by how close we are to the target
        driveOut *= cos(utils::degToRad(angleError));
        // Check if we are at the location or past the timeout
        if((fabs(distance) < PIDs::precision && fabs(angleError) < PIDs::tprecision)||timer.time(vex::msec) > tout) break;
        // Set motor voltages
        PIDs::leftDrive->spin(vex::fwd, utils::toVolt(driveOut + turnOut), vex::volt);
        PIDs::rightDrive->spin(vex::fwd, utils::toVolt(driveOut - turnOut), vex::volt);
        // std::cout << "Distance: " << distance << " DriveOut: " << driveOut << " AngleError: " << angleError << " TurnOut: " << turnOut << std::endl;
        // std::cout << "Left Voltage: " << utils::toVolt(driveOut + turnOut) << " Right Voltage: " << utils::toVolt(driveOut - turnOut) << std::endl;
        std::cout << "driveOut: " << driveOut << " turnOut: " << turnOut << std::endl;
        std::cout << "leftVolt: " << utils::toVolt(driveOut + turnOut) << " rightVolt: " << utils::toVolt(driveOut - turnOut) << std::endl;

        // std::cout << "Target Angle: " << targetAngle << " Current Heading: " << PIDs::imu->heading() << std::endl;
        vex::this_thread::sleep_for(10);
    }
    if (final){
        PIDs::leftDrive->stop();
        PIDs::rightDrive->stop();
    }
}
void turnToAngle(float angle, float minSpeed, float maxSpeed, float tout, bool final, bool wrongWay){
    // Initialize variables outside of loop for performance increase
    Pose2d currentPos = PIDs::Localizer->getPose();
    float targetAngle = angle;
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
        // Check if we are at the location or past the timeout
        if(fabs(angleError) < PIDs::tprecision||timer.time(vex::msec) > tout) break;
        // Set motor voltages
        PIDs::leftDrive->spin(vex::fwd, utils::toVolt(-turnOut), vex::volt);
        PIDs::rightDrive->spin(vex::fwd, utils::toVolt(turnOut), vex::volt);
        vex::this_thread::sleep_for(5);
        std::cout << "AngleError: " << angleError << " TurnOut: " << turnOut << std::endl;
        std::cout << "Left Voltage: " << utils::toVolt(turnOut) << " Right Voltage: " << utils::toVolt(-turnOut) << std::endl;
        std::cout << "Target Angle: " << targetAngle << " Current Heading: " << PIDs::imu->heading() << std::endl;
    }
    if (final){
        PIDs::leftDrive->stop();
        PIDs::rightDrive->stop();
    }
}
void turnToPoint(Point2d pos, float minSpeed, float maxSpeed, float tout, bool final, bool wrongWay){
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
        PIDs::leftDrive->spin(vex::fwd, utils::toVolt(turnOut), vex::volt);
        PIDs::rightDrive->spin(vex::fwd, utils::toVolt(-turnOut), vex::volt);
        vex::this_thread::sleep_for(5);
    }
    if (final){
        PIDs::leftDrive->stop();
        PIDs::rightDrive->stop();
    }
}
}