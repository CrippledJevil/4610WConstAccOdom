#include "autons/motionControllers/PIDs.h"
Point2d bezierPos(float t, Point2d p0, Point2d p1, Point2d p2, Point2d p3) {
    float u = 1 - t;

    return {
        u*u*u * p0.x +
        3*u*u*t * p1.x +
        3*u*t*t * p2.x +
        t*t*t * p3.x,

        u*u*u * p0.y +
        3*u*u*t * p1.y +
        3*u*t*t * p2.y +
        t*t*t * p3.y
    };
}

Point2d bezierD1(float t, Point2d p0, Point2d p1, Point2d p2, Point2d p3) {
    float u = 1 - t;

    return {
        3*u*u*(p1.x - p0.x) +
        6*u*t*(p2.x - p1.x) +
        3*t*t*(p3.x - p2.x),

        3*u*u*(p1.y - p0.y) +
        6*u*t*(p2.y - p1.y) +
        3*t*t*(p3.y - p2.y)
    };
}

Point2d bezierD2(float t, Point2d p0, Point2d p1, Point2d p2, Point2d p3) {
    float u = 1 - t;

    return {
        6*u*(p2.x - 2*p1.x + p0.x) +
        6*t*(p3.x - 2*p2.x + p1.x),

        6*u*(p2.y - 2*p1.y + p0.y) +
        6*t*(p3.y - 2*p2.y + p1.y)
    };
}

float curvatureAt(float t, Point2d p0, Point2d p1, Point2d p2, Point2d p3) {
    Point2d d1 = bezierD1(t, p0, p1, p2, p3);
    Point2d d2 = bezierD2(t, p0, p1, p2, p3);

    float num = fabs(d1.x * d2.y - d1.y * d2.x);
    float den = powf(d1.x*d1.x + d1.y*d1.y, 1.5f);

    if (den < 0.00001f) return 0;
    return num / den;
}

float computeLookahead(float curvature, float minLookahead, float maxLookahead, float kL) {
    return minLookahead + (maxLookahead - minLookahead) / (1 + kL * curvature);
}

void PIDs::followBezier(Point2d* Path, float minSpeed, float maxSpeed, float tMaxSpeed, float tout, float tMax, float tMin, float minLook, float maxLook, float kLookAhead, bool final, bool reverse, bool debug) {

    float t = 0.0f;
    const float tStep = PIDs::tStep;

    vex::timer timer;
    timer.reset();
    while (t < tMax) {

        Pose2d robot = PIDs::Localizer->getPos();
        float robotHeading = robot.theta;

        float curvature = curvatureAt(t, Path[0], Path[1], Path[2], Path[3]);
        float L = computeLookahead(curvature, minLook, maxLook, kLookAhead);

        float searchT = t-tStep;
        Point2d lookahead = Path[3];

        while (true) {
            searchT += tStep;
            Point2d p = bezierPos(searchT, Path[0], Path[1], Path[2], Path[3]);

            float dx = p.x - robot.x;
            float dy = p.y - robot.y;
            float distSq = dx*dx + dy*dy;

            if (distSq >= L*L) {
                lookahead = p;
                break;
            }
            if (searchT > tMax) {
                break;
            }
        }
        if(searchT > tMax) {
            if (debug) std::cout << curvature << ", " << L << std::endl;
            if(t>tMin) break;
            driveToPoint(Path[0], 10, maxSpeed, tMaxSpeed, tout, false, reverse, debug);
            continue;
        };
        if(timer.time(vex::msec) > tout) break;
        
        // 4) Compute robot → lookahead vector
        float dx = lookahead.x - robot.x;
        float dy = lookahead.y - robot.y;

        float targetAngle = utils::wrapAngle360(atan2f(dy, dx) * 180/M_PI);
        if (reverse) targetAngle = utils::wrapAngle360(targetAngle + 180);

        // angle error (shortest direction)
        float angleError = utils::angleDiff(targetAngle, robotHeading);
        float distance = sqrtf(dx*dx + dy*dy);
        // 5) Your requested speed controls:
        float forward = distance * PIDs::bkP;      // scale forward speed
        float turn    = angleError * PIDs::btKp;   // scale turn speed
        // If driving in reverse, the turn sign must be inverted
        // so steering still turns the robot toward the lookahead point.
        if (reverse) turn = turn;
        // clamp speeds to motor limits
        if (reverse) forward = -forward;           // reverse direction

        forward = utils::clamp(forward, -maxSpeed, maxSpeed);

        turn = utils::clamp(turn, -tMaxSpeed, tMaxSpeed);

        // 6) Apply drive command
        leftDrive->spin(vex::fwd, utils::toVolt(forward - turn), vex::volt);
        rightDrive->spin(vex::fwd, utils::toVolt(forward + turn), vex::volt);
        t = searchT;

        if(debug){
            std::cout << "t: " << t << " lookAhead: " << L << std::endl;
            std::cout << "lookahead: " << lookahead.x << ", " << lookahead.y << std::endl;
            std::cout << "maxT: " << tMax << ", tout:" << timer.time(vex::msec) << std::endl;
            std::cout << "robot: " << robot.x << ", " << robot.y << std::endl;
            std::cout << "distance: " << distance << std::endl;
            std::cout << "targetAngle: " << targetAngle << std::endl;
            std::cout << "robotHeading: " << robotHeading << std::endl;
            std::cout << "angleError: " << angleError << std::endl;
            std::cout << "forward: " << forward << std::endl;
            std::cout << "turn: " << turn << std::endl;
            std::cout << "leftDrive: " << utils::toVolt(forward - turn) << std::endl;
            std::cout << "rightDrive: " << utils::toVolt(forward + turn) << std::endl;
            std::cout << "------------------------" << std::endl;
        }
        vex::task::sleep(5+(55*debug));
    }
    driveToPoint(Path[3], 10, maxSpeed, tMaxSpeed, tout, final, reverse, debug);
    std::cout << "Final Pose X: " << PIDs::Localizer->getPos().x << " Y: " << PIDs::Localizer->getPos().y << " Theta: " << PIDs::Localizer->getPos().theta << std::endl;
    leftDrive->stop(vex::brakeType::brake);
    rightDrive->stop(vex::brakeType::brake);
}