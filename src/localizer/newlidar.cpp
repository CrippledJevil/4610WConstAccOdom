// #include "localizer/lidar.h"

// bool lidarLocalizer::doesLidarHitPerpWall(Pose2d line, int wall){
//     if(wall%2==0){ //x wall
//         float wallx = 72*wall;
//         //height of the intersection point with the wall
//         float intersectY = line.theta * (wallx - line.x) + line.y;
//         return (intersectY < 0 || intersectY > 144);
//     }
//     else {
//         float wally = 72*(wall-1);
//         //x coord of the intersection point with the wall
//         float intersectX = (wally - line.y)/line.theta + line.x;
//         return (intersectX < 0 || intersectX > 144);
//     }

// }

// bool lidarLocalizer::isRayBlockedByObstacles(Pose2d line, Pose2d robotPose){
//     //convert point slope to standard form Ax+By+C=0
//     float a = -line.theta;
//     float b = 1;    
//     float c = (line.theta*line.x - line.y);
//     //grab obstacle info from class
//     lidarLocalizer::Obstacle obsList[2] = { obstacleA, obstacleB };
//     // determine quadrant of the robot position to know which mirrored obstacles to check
//     bool xWall = robotPose.x > 72.0f; //true
//     bool yWall = robotPose.y > 72.0f; //false
//     for(int i = 0; i < 2; i++){
//         if(xWall) obsList[i].center.x = 144 - obsList[i].center.x;
//         if(yWall) obsList[i].center.y = 144 - obsList[i].center.y;
//     }
//     //for each obstacle, check distance from center to line using d=|a*x_0+b*y_0+c|/sqrt(a*a+b*b), if less than radius, return true
//     for(int i=0;i<2;i++){
//         auto &obs = obsList[i];
//         if(obs.radius <= 0.0f) continue;
//         float cx = obs.center.x;
//         float cy = obs.center.y;
//         // b isnt needed in 2nd term since b=1
//         float dist = fabs(a*cx + cy + c)/sqrt(a*a + b*b);
//         if(dist < obs.radius) return true;
//     }
//     return false;
// }

// bool lidarLocalizer::isLidarInvalid(lidar* ldr, Pose2d robotPose, int wall){
//     /*----------------------------------*/
//     /* Convert lidar ray to point slope */
//     /*----------------------------------*/
    
//     //find the lidar angle
//     float lidarAngle = robotPose.theta + ldr->relSensorPos.theta;
//     float lidarAngleRad = utils::degToRad(lidarAngle);
//     //check for slope of infinity
//     if(cos(lidarAngleRad) == 0 ) return false; 

//     float m = sin(lidarAngleRad) / cos(lidarAngleRad); // slope = tan(theta)
//     //find the sensor global position
//     float sx = robotPose.x + ldr->relSensorPos.x * cos(utils::degToRad(robotPose.theta)) - ldr->relSensorPos.y * sin(utils::degToRad(robotPose.theta));
//     float sy = robotPose.y + ldr->relSensorPos.x * sin(utils::degToRad(robotPose.theta)) + ldr->relSensorPos.y * cos(utils::degToRad(robotPose.theta));

//     /*--------------------------------------*/
//     /* Check both forms of lidar invalidity */
//     /*--------------------------------------*/
//     return doesLidarHitPerpWall(Pose2d(sx, sy, m), wall) || isRayBlockedByObstacles(Pose2d(sx, sy, m), robotPose);
// }

// Pose2d lidarLocalizer::getLidarDeltas(Pose2d odomPose){
//     //determine which walls we're measuring against
//     bool xWall = odomPose.x > 72.0f; //true
//     bool yWall = odomPose.y > 72.0f; //false
//     /*--------------------------------------*/
//     /*    Figure out which lidars to use    */
//     /*--------------------------------------*/
//     float headingDeg = odomPose.theta;
//     //Use bucket method to determine which lidar is facing which wall
//     int direction = floor((headingDeg+45)/90);
//     if(direction == 4) direction = 0;
//     lidar lidars[4] = {*frontLidar, *rightLidar, *backLidar, *leftLidar};
//     lidar xlidar = lidars[xWall ? direction : (direction + 2) % 4];
//     lidar ylidar = lidars[yWall ? (direction + 1) % 4 : (direction + 3) % 4];
//     //check if either lidar is invalid, if so, return (0, 0, 0)
//     if(isLidarInvalid(&xlidar, odomPose, xWall ? 2 : 0) || isLidarInvalid(&ylidar, odomPose, yWall ? 3 : 1)){
//         return Pose2d(0, 0, 0);
//     }
//     /*--------------------------------------*/
//     /*    Compute robot X/Y corrections     */
//     /*  (without using sx/sy or odom X/Y)  */
//     /*--------------------------------------*/

//     float headingRad = utils::degToRad(headingDeg);

//     // X-facing lidar calculations
//     float measuredX = xlidar.sensor->objectDistance(vex::inches);
//     float sensorAngleX_rad = utils::degToRad(xlidar.relSensorPos.theta);
//     float ux = cos(sensorAngleX_rad);
//     float uy = sin(sensorAngleX_rad);
//     // point in robot frame (relative to robot origin)
//     float rx = xlidar.relSensorPos.x + measuredX * ux;
//     float ry = xlidar.relSensorPos.y + measuredX * uy;
//     // rotate into world-aligned components (relative to robot origin)
//     float rx_world = rx * cos(headingRad) - ry * sin(headingRad);
//     float ry_world = rx * sin(headingRad) + ry * cos(headingRad);
//     float wallX = xWall ? 144.0f : 0.0f;
//     float robotX_est = wallX - rx_world;

//     // Y-facing lidar calculations
//     float measuredY = ylidar.sensor->objectDistance(vex::inches);
//     float sensorAngleY_rad = utils::degToRad(ylidar.relSensorPos.theta);
//     float vx = cos(sensorAngleY_rad);
//     float vy = sin(sensorAngleY_rad);
//     float sx_r = ylidar.relSensorPos.x + measuredY * vx;
//     float sy_r = ylidar.relSensorPos.y + measuredY * vy;
//     float sx_world = sx_r * cos(headingRad) - sy_r * sin(headingRad);
//     float sy_world = sx_r * sin(headingRad) + sy_r * cos(headingRad);
//     float wallY = yWall ? 144.0f : 0.0f;
//     float robotY_est = wallY - sy_world;
//     // -------------------------------
//     // Sensor error bounding box
//     // -------------------------------
//     // Sensor error spec (given in mm):
//     // - if measured > 200mm -> +-5% of measured distance
//     // - else -> +-15mm
//     const float MM_TO_IN = 1.0f / 25.4f; // multiply mm by this to get inches
//     const float THRESHOLD_MM = 200.0f;
//     const float CLOSE_ERR_MM = 15.0f;

//     // X lidar error (inches)
//     float measuredX_mm = measuredX / MM_TO_IN; // convert inches to mm
//     float errX_dist_in;
//     if(measuredX_mm > THRESHOLD_MM) errX_dist_in = measuredX * 0.05f;
//     else errX_dist_in = CLOSE_ERR_MM * MM_TO_IN;

//     // Y lidar error (inches)
//     float measuredY_mm = measuredY / MM_TO_IN;
//     float errY_dist_in;
//     if(measuredY_mm > THRESHOLD_MM) errY_dist_in = measuredY * 0.05f;
//     else errY_dist_in = CLOSE_ERR_MM * MM_TO_IN;

//     // Project distance error onto world axes using lidar world angles
//     float lidarX_world_angle = headingRad + sensorAngleX_rad;
//     float lidarY_world_angle = headingRad + sensorAngleY_rad;
//     float errX_world = errX_dist_in * fabs(cos(lidarX_world_angle)); // error along world X from X-lidar
//     float errY_world = errY_dist_in * fabs(sin(lidarY_world_angle)); // error along world Y from Y-lidar

//     // If the odometry pose lies within the bounding box centered at (robotX_est, robotY_est)
//     // with half-width errX_world and half-height errY_world, then the odom is within sensor error.
//     bool insideX = (odomPose.x >= (robotX_est - errX_world)) && (odomPose.x <= (robotX_est + errX_world));
//     bool insideY = (odomPose.y >= (robotY_est - errY_world)) && (odomPose.y <= (robotY_est + errY_world));
//     if(insideX && insideY){
//         return Pose2d(0, 0, 0);
//     }

//     // Otherwise return correction deltas to the nearest point on the bounding box edge
//     float minX = robotX_est - errX_world;
//     float maxX = robotX_est + errX_world;
//     float minY = robotY_est - errY_world;
//     float maxY = robotY_est + errY_world;

//     float targetX = odomPose.x;
//     if(targetX < minX) targetX = minX;
//     else if(targetX > maxX) targetX = maxX;

//     float targetY = odomPose.y;
//     if(targetY < minY) targetY = minY;
//     else if(targetY > maxY) targetY = maxY;

//     float deltaX = targetX - odomPose.x;
//     float deltaY = targetY - odomPose.y;
//     return Pose2d(deltaX, deltaY, 0);
// }