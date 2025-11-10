// /*
//  * lidar.cpp
//  *
//  * Purpose:
//  *   Provide lidar-based corrections to the robot odometry by comparing
//  *   distance sensor readings against known field walls while handling
//  *   common failure modes (blocked beams by obstacles or perpendicular walls,
//  *   sensor accuracy limits, and mirrored obstacles placed symmetrically
//  *   in each field quadrant).
//  *
//  * Assumptions / Units:
//  * - The field coordinate system ranges from 0..144 (inches) on both X and Y.
//  * - All linear distances in this file are in inches. The lidar sensors are
//  *   queried with vex::distanceUnits::in.
//  * - Pose2d contains x, y (inches) and theta (degrees).
//  *
//  * High-level algorithm (see getLidarDeltas):
//  * 1) Choose which two lidars correspond to the nearest X and Y walls based on
//  *    current odometry and IMU heading.
//  * 2) Read distances from the chosen sensors (and fallbacks) and compute the
//  *    global measured point for each sensor beam.
//  * 3) Reject readings that: pass through configured obstacles, hit a perpendicular
//  *    wall first (measured point not on intended wall), or are otherwise invalid.
//  * 4) For accepted readings, compute the robot's distance-to-wall derived from the
//  *    sensor and compare it to odometry; if odometry is already within the sensor's
//  *    accuracy, skip correction for that axis, otherwise compute and apply a correction.
//  */

// #include "localizer/lidar.h"
// #include <cmath>
// #include <cstdio>

// // helper: check if segment (sx,sy)->(mx,my) intersects circle at (cx,cy) with radius r
// static bool segmentIntersectsCircle(float sx, float sy, float mx, float my, float cx, float cy, float r){
//     float dx = mx - sx;
//     float dy = my - sy;
//     float fx = sx - cx;
//     float fy = sy - cy;
//     float a = dx*dx + dy*dy;
//     float b = 2*(fx*dx + fy*dy);
//     float c = fx*fx + fy*fy - r*r;
//     float disc = b*b - 4*a*c;
//     if(disc < 0) return false;
//     disc = sqrt(disc);
//     float t1 = (-b - disc) / (2*a);
//     float t2 = (-b + disc) / (2*a);
//     if((t1 >= 0.0f && t1 <= 1.0f) || (t2 >= 0.0f && t2 <= 1.0f)) return true;
//     return false;
// }

// bool lidarLocalizer::isRayBlockedByObstacles(float sx, float sy, float mx, float my){
//     // For each unique obstacle, check its 4 mirrored positions across the field center
//     // (field size comes from the instance's configuration so it can be tuned).
//     float FIELD_MAX = this->fieldMaxIn;
//     lidarLocalizer::Obstacle obsList[2] = { obstacleA, obstacleB };
//     for(int i=0;i<2;i++){
//         auto &obs = obsList[i];
//         if(obs.radius <= 0.0f) continue;
//         float cx = obs.center.x;
//         float cy = obs.center.y;
//         // four mirrors
//         float centers[4][2] = {
//             {cx, cy},
//             {FIELD_MAX - cx, cy},
//             {cx, FIELD_MAX - cy},
//             {FIELD_MAX - cx, FIELD_MAX - cy}
//         };
//         for(int k=0;k<4;k++){
//             if(segmentIntersectsCircle(sx, sy, mx, my, centers[k][0], centers[k][1], obs.radius)) return true;
//         }
//     }
//     return false;
// }

// // --- Small helper utilities to keep getLidarDeltas readable ---

// // Read a sensor distance in inches and validate positive result.
// static bool readSensorDistance(const lidar &l, float &outDist){
//     if(l.sensor == nullptr) return false;
//     outDist = l.sensor->objectDistance(vex::distanceUnits::in);
//     return outDist > 0.0f;
// }

// // Rotate a sensor-relative offset into the global frame using robot heading cos/sin.
// static void relToGlobal(const Pose2d &rel, float cosT, float sinT, float &outX, float &outY){
//     outX = rel.x * cosT - rel.y * sinT;
//     outY = rel.x * sinT + rel.y * cosT;
// }

// // Compute the measured (global) point reported by a sensor at (sx,sy) with measured distance
// static void computeMeasuredPoint(float sx, float sy, float dist, float sensorAbsRad, float &mx, float &my){
//     mx = sx + dist * cos(sensorAbsRad);
//     my = sy + dist * sin(sensorAbsRad);
// }

// // Compute sensor-derived robot distance to wall for X axis (robot-centered coordinate)
// static float sensorDerivedRobotDistX(float relGlobalX, float dist, float sensorAbsRad){
//     return relGlobalX + dist * cos(sensorAbsRad);
// }

// // Compute sensor-derived robot distance to wall for Y axis
// static float sensorDerivedRobotDistY(float relGlobalY, float dist, float sensorAbsRad){
//     return relGlobalY + dist * sin(sensorAbsRad);
// }

// // Return whether odom's robot->wall distance is within sensor tolerance (abs or 5%)
// static bool odomWithinTolerance(float odomRobotDist, float sensorDerivedRobotDist, float distThreshIn, float absErrIn){
//     float tolerance = (sensorDerivedRobotDist <= distThreshIn) ? absErrIn : 0.05f * sensorDerivedRobotDist;
//     return fabs(odomRobotDist - sensorDerivedRobotDist) <= tolerance;
// }

// // attemptSensorCorrection:
// // - self: pointer to the lidarLocalizer (used for obstacle checks)
// // - sensor: the lidar struct for the sensor being tested
// // - rel_global_x / rel_global_y: precomputed sensor offset in global frame
// // - sx/sy: sensor global position
// // - dist: measured distance in inches
// // - isX: true when processing X axis, false for Y axis
// // - wallIsMax: true when measuring against max wall (144), false for min wall (0)
// // - wallCoord: coordinate of the wall (0 or 144)
// // - odomPose: robot odometry pose
// // - DIST_THRESH_IN / ABS_ERR_IN / PERP_WALL_TOL_IN: tolerance parameters
// // - outNewAxis: output corrected robot coordinate (x or y)
// // Returns true if this sensor produced an acceptable correction (outNewAxis set). False otherwise.
// static bool attemptSensorCorrection(lidarLocalizer* self, const lidar &sensor, float rel_global_x, float rel_global_y,
//     float sx, float sy, float dist, bool isX, bool wallIsMax, float wallCoord, const Pose2d &odomPose,
//     float DIST_THRESH_IN, float ABS_ERR_IN, float PERP_WALL_TOL_IN, float &outNewAxis){
//     // compute sensor absolute angle and measured global point
//     float sensorAbsDeg = odomPose.theta + sensor.relSensorPos.theta;
//     float sensorAbsRad = utils::degToRad(sensorAbsDeg);
//     float measuredX = sx + dist * cos(sensorAbsRad);
//     float measuredY = sy + dist * sin(sensorAbsRad);

//     // 1) obstacle blocking: if the ray intersects a defined obstacle, reject
//     if(self->isRayBlockedByObstacles(sx, sy, measuredX, measuredY)) return false;

//     // 2) perpendicular wall check: verify the measured point lies on the expected wall
//     if(isX){
//         if(fabs(measuredX - wallCoord) > PERP_WALL_TOL_IN) return false;
//     } else {
//         if(fabs(measuredY - wallCoord) > PERP_WALL_TOL_IN) return false;
//     }

//     // 3) compare odom vs sensor-derived robot distance-to-wall. If odom is already
//     // within the sensor's accuracy band, we skip correction (keep odom value)
//     float sensorDerivedRobotDist = isX ? sensorDerivedRobotDistX(rel_global_x, dist, sensorAbsRad) : sensorDerivedRobotDistY(rel_global_y, dist, sensorAbsRad);
//     float odomRobotDist = 0.0f;
//     if(isX) odomRobotDist = wallIsMax ? (wallCoord - odomPose.x) : (odomPose.x - wallCoord);
//     else odomRobotDist = wallIsMax ? (wallCoord - odomPose.y) : (odomPose.y - wallCoord);

//     if(odomWithinTolerance(odomRobotDist, sensorDerivedRobotDist, DIST_THRESH_IN, ABS_ERR_IN)){
//         // odom is close enough; no change needed
//         outNewAxis = isX ? odomPose.x : odomPose.y;
//         return true;
//     }

//     // 4) otherwise compute corrected robot coordinate from the sensor reading and rel offset
//     if(isX){
//         outNewAxis = wallCoord - rel_global_x - dist * cos(sensorAbsRad);
//     } else {
//         outNewAxis = wallCoord - rel_global_y - dist * sin(sensorAbsRad);
//     }
//     return true;
// }

// // Forward declaration for axis processing helper used below in getLidarDeltas
// static bool attemptSensorCorrection(lidarLocalizer* self, const lidar &sensor, float rel_global_x, float rel_global_y,
//     float sx, float sy, float dist, bool isX, bool wallIsMax, float wallCoord, const Pose2d &odomPose,
//     float DIST_THRESH_IN, float ABS_ERR_IN, float PERP_WALL_TOL_IN, float &outNewAxis);


// Pose2d lidarLocalizer::getLidarDeltas(Pose2d odomPose){
//     //1: find closest walls (field assumed 0..144)
//     bool xWall = odomPose.x > 72.0f;
//     bool yWall = odomPose.y > 72.0f;

//     // NOTE: xWall/yWall are booleans saying whether the robot is closer to the
//     // max side (144) of the field along that axis. We pick the wall we expect
//     // the lidar to be measuring against.

//     //2: figure out which lidars to use.
//     // We compute a discrete robot rotation sector (0..3) based on IMU heading.
//     // The sector is used to index the lidars array which is ordered as
//     // {front, right, back, left} so we can map world X and Y directions to
//     // whichever physical sensors currently face those directions.
//     double headingDeg = 0.0;
//     if(imu) headingDeg = imu->heading();
//     int botRotation = (int)floor((headingDeg + 45.0) / 90.0);
//     botRotation = ((botRotation % 4) + 4) % 4; // make sure in [0,3]

//     // Debug: print high-level call info
//     if(this->debugEnabled){
//         printf("getLidarDeltas: odom=(%.2f, %.2f, %.1f), imuHeading=%.2f, botRotation=%d\n", odomPose.x, odomPose.y, odomPose.theta, headingDeg, botRotation);
//     }

//     lidar lidars[4] = {*(frontLidar), *(rightLidar), *(backLidar), *(leftLidar)};
//     int xIndex = xWall ? (0 - botRotation + 4) % 4 : (2 - botRotation + 4) % 4;
//     int yIndex = yWall ? (1 - botRotation + 4) % 4 : (3 - botRotation + 4) % 4;
//     lidar xlidar = lidars[xIndex];
//     lidar ylidar = lidars[yIndex];

//     //3: read sensor distances (inches) with basic validity checks
//     // We only require positive readings here; later logic uses the object's
//     // configured accuracy model (distThreshIn, absErrIn) to decide whether
//     // to accept or ignore a correction.
//     // Pull tunable params from the instance members so they can be configured
//     // via the constructor.
//     float DIST_THRESH_IN = this->distThreshIn;
//     float ABS_ERR_IN = this->absErrIn;

//     bool xValid = xlidar.sensor != nullptr;
//     bool yValid = ylidar.sensor != nullptr;
//     float xDist = 0.0f, yDist = 0.0f;
//     if(xValid){
//         xDist = xlidar.sensor->objectDistance(vex::distanceUnits::in);
//         if(!(xDist > 0.0f)) xValid = false;
//     }
//     if(yValid){
//         yDist = ylidar.sensor->objectDistance(vex::distanceUnits::in);
//         if(!(yDist > 0.0f)) yValid = false;
//     }

//     //4: rotate each sensor's mounting offset into the global frame so we can
//     //   form a global sensor position (sx,sy) and reason about the beam geometry.
//     float thRad = utils::degToRad(odomPose.theta);
//     float cosT = cos(thRad);
//     float sinT = sin(thRad);

//     float xl_rel_global_x = xlidar.relSensorPos.x * cosT - xlidar.relSensorPos.y * sinT;
//     float xl_rel_global_y = xlidar.relSensorPos.x * sinT + xlidar.relSensorPos.y * cosT;

//     float yl_rel_global_x = ylidar.relSensorPos.x * cosT - ylidar.relSensorPos.y * sinT;
//     float yl_rel_global_y = ylidar.relSensorPos.x * sinT + ylidar.relSensorPos.y * cosT;

//     // compute sensor global positions (sx, sy)
//     float xl_sensor_global_x = odomPose.x + xl_rel_global_x;
//     float xl_sensor_global_y = odomPose.y + xl_rel_global_y;
//     float yl_sensor_global_x = odomPose.x + yl_rel_global_x;
//     float yl_sensor_global_y = odomPose.y + yl_rel_global_y;

//     //5: compute corrected robot X/Y using wall coordinate and sensor absolute orientation
//     // For each axis we:
//     //  - try the primary sensor mapped to that axis
//     //  - if it appears blocked or invalid, try the opposite-facing sensor (fallback)
//     //  - if an accepted sensor is found, compute the sensor-derived robot distance
//     //    and compare against odom; if odom is already within the sensor's accuracy
//     //    we skip correction, otherwise compute corrected coordinate.
//     float newX = odomPose.x; // fallback to odom if invalid
//     float newY = odomPose.y;

//     if(xValid){
//         // process primary sensor for X axis; if it fails we'll try the opposite-facing fallback below
//         float wallX = xWall ? this->fieldMaxIn : 0.0f;
//         float outNew = odomPose.x;
//         bool accepted = attemptSensorCorrection(this, xlidar, xl_rel_global_x, xl_rel_global_y, xl_sensor_global_x, xl_sensor_global_y,
//             xDist, true, xWall, wallX, odomPose, DIST_THRESH_IN, ABS_ERR_IN, this->perpWallTolIn, outNew);
//         if(this->debugEnabled){
//             printf("X-axis primary sensor idx=%d dist=%.2f sx=%.2f sy=%.2f -> accepted=%d outNew=%.2f\n", xIndex, xDist, xl_sensor_global_x, xl_sensor_global_y, accepted, outNew);
//         }
//         if(accepted){ newX = outNew; xValid = true; }
//         else {
//             // try fallback: opposite-facing sensor (180 deg rotated)
//             int altXIndex = (xIndex + 2) % 4;
//             if(altXIndex != xIndex){
//                 lidar alt = lidars[altXIndex];
//                 float altDist = 0.0f;
//                 if(readSensorDistance(alt, altDist)){
//                     float alt_rel_global_x = alt.relSensorPos.x * cosT - alt.relSensorPos.y * sinT;
//                     float alt_rel_global_y = alt.relSensorPos.x * sinT + alt.relSensorPos.y * cosT;
//                     float alt_sensor_global_x = odomPose.x + alt_rel_global_x;
//                     float alt_sensor_global_y = odomPose.y + alt_rel_global_y;
//                     float outAlt = odomPose.x;
//                     bool acceptedAlt = attemptSensorCorrection(this, alt, alt_rel_global_x, alt_rel_global_y, alt_sensor_global_x, alt_sensor_global_y,
//                         altDist, true, xWall, wallX, odomPose, DIST_THRESH_IN, ABS_ERR_IN, this->perpWallTolIn, outAlt);
//                     if(this->debugEnabled){
//                         printf("X-axis fallback sensor idx=%d dist=%.2f sx=%.2f sy=%.2f -> accepted=%d outAlt=%.2f\n", altXIndex, altDist, alt_sensor_global_x, alt_sensor_global_y, acceptedAlt, outAlt);
//                     }
//                     if(acceptedAlt){ newX = outAlt; xValid = true; }
//                     else xValid = false;
//                 } else xValid = false;
//             } else xValid = false;
//         }
//     }
//     if(yValid){
//         // process primary sensor for Y axis; if it fails we'll try opposite-facing fallback
//         float wallY = yWall ? this->fieldMaxIn : 0.0f;
//         float outNewY = odomPose.y;
//         bool acceptedY = attemptSensorCorrection(this, ylidar, yl_rel_global_x, yl_rel_global_y, yl_sensor_global_x, yl_sensor_global_y,
//             yDist, false, yWall, wallY, odomPose, DIST_THRESH_IN, ABS_ERR_IN, this->perpWallTolIn, outNewY);
//         if(acceptedY){ newY = outNewY; yValid = true; }
//         else {
//             int altYIndex = (yIndex + 2) % 4;
//             if(altYIndex != yIndex){
//                 lidar alt = lidars[altYIndex];
//                 float altDist = 0.0f;
//                 if(readSensorDistance(alt, altDist)){
//                     float alt_rel_global_x = alt.relSensorPos.x * cosT - alt.relSensorPos.y * sinT;
//                     float alt_rel_global_y = alt.relSensorPos.x * sinT + alt.relSensorPos.y * cosT;
//                     float alt_sensor_global_x = odomPose.x + alt_rel_global_x;
//                     float alt_sensor_global_y = odomPose.y + alt_rel_global_y;
//                     float outAltY = odomPose.y;
//                     bool acceptedAltY = attemptSensorCorrection(this, alt, alt_rel_global_x, alt_rel_global_y, alt_sensor_global_x, alt_sensor_global_y,
//                         altDist, false, yWall, wallY, odomPose, DIST_THRESH_IN, ABS_ERR_IN, this->perpWallTolIn, outAltY);
//                     if(this->debugEnabled){
//                         printf("Y-axis fallback sensor idx=%d dist=%.2f sx=%.2f sy=%.2f -> accepted=%d outAltY=%.2f\n", altYIndex, altDist, alt_sensor_global_x, alt_sensor_global_y, acceptedAltY, outAltY);
//                     }
//                     if(acceptedAltY){ newY = outAltY; yValid = true; }
//                     else yValid = false;
//                 } else yValid = false;
//             } else yValid = false;
//         }
//     }

//     //6: return deltas (no heading correction in this function)
//     return Pose2d(newX - odomPose.x, newY - odomPose.y, 0);
// }

// // --- Small helper utilities to keep getLidarDeltas readable ---

// // Read a sensor distance in inches and validate positive result.
// static bool readSensorDistance(const lidar &l, float &outDist){
//     if(l.sensor == nullptr) return false;
//     outDist = l.sensor->objectDistance(vex::distanceUnits::in);
//     return outDist > 0.0f;
// }

// // Rotate a sensor-relative offset into the global frame using robot heading cos/sin.
// static void relToGlobal(const Pose2d &rel, float cosT, float sinT, float &outX, float &outY){
//     outX = rel.x * cosT - rel.y * sinT;
//     outY = rel.x * sinT + rel.y * cosT;
// }

// // Compute the measured (global) point reported by a sensor at (sx,sy) with measured distance
// static void computeMeasuredPoint(float sx, float sy, float dist, float sensorAbsRad, float &mx, float &my){
//     mx = sx + dist * cos(sensorAbsRad);
//     my = sy + dist * sin(sensorAbsRad);
// }

// // Compute sensor-derived robot distance to wall for X axis (robot-centered coordinate)
// static float sensorDerivedRobotDistX(float relGlobalX, float dist, float sensorAbsRad){
//     return relGlobalX + dist * cos(sensorAbsRad);
// }

// // Compute sensor-derived robot distance to wall for Y axis
// static float sensorDerivedRobotDistY(float relGlobalY, float dist, float sensorAbsRad){
//     return relGlobalY + dist * sin(sensorAbsRad);
// }

// // Return whether odom's robot->wall distance is within sensor tolerance (abs or 5%)
// static bool odomWithinTolerance(float odomRobotDist, float sensorDerivedRobotDist, float distThreshIn, float absErrIn){
//     float tolerance = (sensorDerivedRobotDist <= distThreshIn) ? absErrIn : 0.05f * sensorDerivedRobotDist;
//     return fabs(odomRobotDist - sensorDerivedRobotDist) <= tolerance;
// }

// // attemptSensorCorrection:
// // - self: pointer to the lidarLocalizer (used for obstacle checks)
// // - sensor: the lidar struct for the sensor being tested
// // - rel_global_x / rel_global_y: precomputed sensor offset in global frame
// // - sx/sy: sensor global position
// // - dist: measured distance in inches
// // - isX: true when processing X axis, false for Y axis
// // - wallIsMax: true when measuring against max wall (144), false for min wall (0)
// // - wallCoord: coordinate of the wall (0 or 144)
// // - odomPose: robot odometry pose
// // - DIST_THRESH_IN / ABS_ERR_IN / PERP_WALL_TOL_IN: tolerance parameters
// // - outNewAxis: output corrected robot coordinate (x or y)
// // Returns true if this sensor produced an acceptable correction (outNewAxis set). False otherwise.
// static bool attemptSensorCorrection(lidarLocalizer* self, const lidar &sensor, float rel_global_x, float rel_global_y,
//     float sx, float sy, float dist, bool isX, bool wallIsMax, float wallCoord, const Pose2d &odomPose,
//     float DIST_THRESH_IN, float ABS_ERR_IN, float PERP_WALL_TOL_IN, float &outNewAxis){
//     // compute sensor absolute angle and measured global point
//     float sensorAbsDeg = odomPose.theta + sensor.relSensorPos.theta;
//     float sensorAbsRad = utils::degToRad(sensorAbsDeg);
//     float measuredX = sx + dist * cos(sensorAbsRad);
//     float measuredY = sy + dist * sin(sensorAbsRad);

//     // 1) obstacle blocking: if the ray intersects a defined obstacle, reject
//     if(self->isRayBlockedByObstacles(sx, sy, measuredX, measuredY)) return false;

//     // 2) perpendicular wall check: verify the measured point lies on the expected wall
//     if(isX){
//         if(fabs(measuredX - wallCoord) > PERP_WALL_TOL_IN) return false;
//     } else {
//         if(fabs(measuredY - wallCoord) > PERP_WALL_TOL_IN) return false;
//     }

//     // 3) compare odom vs sensor-derived robot distance-to-wall. If odom is already
//     // within the sensor's accuracy band, we skip correction (keep odom value)
//     float sensorDerivedRobotDist = isX ? sensorDerivedRobotDistX(rel_global_x, dist, sensorAbsRad) : sensorDerivedRobotDistY(rel_global_y, dist, sensorAbsRad);
//     float odomRobotDist = 0.0f;
//     if(isX) odomRobotDist = wallIsMax ? (wallCoord - odomPose.x) : (odomPose.x - wallCoord);
//     else odomRobotDist = wallIsMax ? (wallCoord - odomPose.y) : (odomPose.y - wallCoord);

//     if(odomWithinTolerance(odomRobotDist, sensorDerivedRobotDist, DIST_THRESH_IN, ABS_ERR_IN)){
//         // odom is close enough; no change needed
//         outNewAxis = isX ? odomPose.x : odomPose.y;
//         return true;
//     }

//     // 4) otherwise compute corrected robot coordinate from the sensor reading and rel offset
//     if(isX){
//         outNewAxis = wallCoord - rel_global_x - dist * cos(sensorAbsRad);
//     } else {
//         outNewAxis = wallCoord - rel_global_y - dist * sin(sensorAbsRad);
//     }
//     return true;
// }
// }