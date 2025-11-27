#include "autons/motionControllers/PIDs.h"

namespace PIDs {
Point2d calcLookAheadPoint(Pose2d currentPos, std::vector<Point2d> path, float lookahead){
    return {0, 0};
}

float calcLookAheadDistance(Pose2d currentPos, std::vector<Point2d> path, float velo){
    return 0.0f;
}

void purePursuit(std::vector<Point2d> path, float minSpeed, float maxSpeed, float tout, bool final, bool reverse, bool wrongWay){
    // Initialize variables outside of loop for performance increase
    Pose2d pos;
    Point2d currentPos;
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

    float lookahead = 0.0f;
    while(true){
        // Grab position data and calculate errors
        currentPos = PIDs::Localizer->getPose();
        lookahead = calcLookAheadDistance(currentPos, path, driveOut);
        pos = calcLookAheadPoint(currentPos, path, lookahead);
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
        driveOut = utils::clamp(driveOut, minSpeed, maxSpeed);
        //scale the driveSpeed by how close we are to the target
        driveOut *= cos(utils::degToRad(angleError));
        // Check if we are at the location or past the timeout
        if((fabs(distance) < PIDs::precision && fabs(angleError) < PIDs::tprecision)||timer.time(vex::msec) > tout) break;
        // Set motor voltages
        PIDs::leftDrive->spin(vex::fwd, utils::toVolt(driveOut + turnOut), vex::volt);
        PIDs::rightDrive->spin(vex::fwd, utils::toVolt(driveOut - turnOut), vex::volt);
        vex::this_thread::sleep_for(5);
    }
    if (final){
        PIDs::leftDrive->stop();
        PIDs::rightDrive->stop();
    }
}
}