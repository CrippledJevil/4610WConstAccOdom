// #include "autons/motionControllers/PIDs.h"
// namespace PIDs{
//     std::vector<Point2d> findCircleLineIntersections(
//     double cx, double cy, double r,
//     double x1, double y1, double x2, double y2 ) {
//     std::vector<Point2d> intersections;

//         double dx = x2 - x1;
//         double dy = y2 - y1;
//         double fx = x1 - cx;
//         double fy = y1 - cy;

//         double a = dx * dx + dy * dy;
//         double b = 2 * (fx * dx + fy * dy);
//         double c = fx * fx + fy * fy - r * r;

//         double discriminant = b * b - 4 * a * c;

//         if (discriminant < 0) {
//             // No real intersections
//             return intersections;
//         } else if (discriminant == 0) {
//             // One intersection (tangent)
//             double t = -b / (2 * a);
//             intersections.push_back({x1 + t * dx, y1 + t * dy});
//         } else {
//             // Two intersections
//             double sqrtDiscriminant = std::sqrt(discriminant);
//             double t1 = (-b - sqrtDiscriminant) / (2 * a);
//             double t2 = (-b + sqrtDiscriminant) / (2 * a);
//             intersections.push_back({x1 + t1 * dx, y1 + t1 * dy});
//             intersections.push_back({x1 + t2 * dx, y1 + t2 * dy});
//         }

//         return intersections;
//     }
//     Point2d calcLookAheadPoint(const Pose2d& currentPos, const std::vector<Point2d>& path, float lookAheadDist){
//         for(int i = path.size()-1; i > 0; i--){
//             std::vector<Point2d> intersections = findCircleLineIntersections(
//                 currentPos.x, currentPos.y, lookAheadDist,
//                 path[i].x, path[i].y,
//                 path[i-1].x, path[i-1].y
//             );
//             if(intersections.empty())continue;
//             if(intersections.size()==1) return intersections[0];
//             double d1 = std::hypot(intersections[0].x - path[i].x, intersections[0].y - path[i].y);
//             double d2 = std::hypot(intersections[1].x - path[i].x, intersections[1].y - path[i].y);
//             Point2d closest = (d1 < d2) ? intersections[0] : intersections[1];
//             return closest;
//         }
//     }
//     void purePursuit(std::vector<Point2d> path, float minSpeed, float maxSpeed, float tout, bool final){
//         Pose2d currentPos = PIDs::Localizer->getPos();
//         Point2d lookAheadPoint = calcLookAheadPoint(currentPos, path, 12.0f);
//         // Initialize variables outside of loop for performance increase
//         float distance = 0;
//         float targetAngle = 0;
//         float angleError = 0;
//         float prevAngleError = angleError;

//         float P = 0;
//         float I = 0;
//         float D = 0;
//         float prevP = 0;
//         float driveOut = 0;

//         float tP = 0;
//         float tI = 0;
//         float tD = 0;
//         float tprevP = 0;
//         float turnOut = 0;

//         vex::timer timer;
//         timer.reset();
//         while(true){
//             // Grab position data and calculate errors
//             currentPos = PIDs::Localizer->getPos();
//             lookAheadPoint = calcLookAheadPoint(currentPos, path, 12.0f);
//             distance = utils::distanceBetweenPoints(Point2d(currentPos.x, currentPos.y), lookAheadPoint);
//             targetAngle = utils::angleBetweenPoints(Point2d(currentPos.x, currentPos.y), lookAheadPoint);
//             angleError = utils::angleDiff(targetAngle, PIDs::imu->heading());
//             prevAngleError = angleError;
//             // Drive PID calculations
//             P = distance;
//             if (P*prevP < 0) I = 0;
//             I += distance;
//             D = P-prevP;
//             prevP = P;
//             driveOut = (P*PIDs::kP) + (I*PIDs::kI) + (D*PIDs::kD);
//             //Turn PID calculations
//             tP = angleError;
//             if (tP*tprevP < 0) tI = 0;
//             tI += angleError;
//             tD = tP - tprevP;
//             tprevP = tP;
//             turnOut = (tP*PIDs::tkP) + (tI*PIDs::tkI) + (tD*PIDs::tkD);
//             // Clamp outputs
//             if(driveOut < minSpeed&&!final) break;
//             driveOut = utils::clamp(driveOut, minSpeed, maxSpeed);
//             // Check if we are at the location or past the timeout
//             if((fabs(distance) < PIDs::precision && fabs(angleError) < PIDs::tprecision)||timer.time(vex::msec) > tout) break;
//             // Set motor voltages
//             PIDs::leftDrive->spin(vex::fwd, utils::toVolt(driveOut + turnOut), vex::volt);
//             PIDs::rightDrive->spin(vex::fwd, utils::toVolt(driveOut - turnOut), vex::volt);
//             vex::this_thread::sleep_for(5);
//         }
//         if (final){
//             PIDs::leftDrive->stop();
//             PIDs::rightDrive->stop();
//         }
//     }
// }