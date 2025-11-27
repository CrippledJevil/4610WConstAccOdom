#include "autons/localizer/lidar.h"
//DONT INCLUDE xYcomp and yXcomp
bool lidarLocalizer::doesLidarHitPerpWall(Pose2d line, int wall){
    // handle near-infinite or near-zero slopes carefully to avoid division by zero
    const float SLOPE_INF = 1e7f;
    const float EPS = 1e-7f;
    if(fabs(line.theta) >= SLOPE_INF) return (wall%2)==0;
    if(fabs(line.theta) <= EPS) return (wall%2)==1;
    if(wall%2==0){ //x wall
        float wallx = 72*wall;
        //height of the intersection point with the wall
        float intersectY = line.theta * (wallx - line.x) + line.y;
        return (intersectY < 0 || intersectY > 144);
    }
    else {
        float wally = 72*(wall-1);
        //x coord of the intersection point with the wall
        float intersectX = (wally - line.y)/line.theta + line.x;
        return (intersectX < 0 || intersectX > 144);
    }
}

bool lidarLocalizer::isRayBlockedByObstacles(Pose2d line, Pose2d robotPose, float dirX, float dirY){
    //convert point slope to standard form Ax+By+C=0
    float a = -line.theta;
    float b = 1;    
    float c = (line.theta*line.x - line.y);
    //grab obstacle info from class
    lidarLocalizer::Obstacle obsList[2] = {obstacleA, obstacleB};
    // determine quadrant of the robot position to know which mirrored obstacles to check
    bool xWall = robotPose.x > 72.0f; //true
    bool yWall = robotPose.y > 72.0f; //false
    for(int i = 0; i < 2; i++){
        if(xWall) obsList[i].center.x = 144 - obsList[i].center.x;
        if(yWall) obsList[i].center.y = 144 - obsList[i].center.y;
    }
    //for each obstacle, check distance from center to line using d=|a*x_0+b*y_0+c|/sqrt(a*a+b*b), if less than radius, return true
    for(int i=0;i<2;i++){
        auto &obs = obsList[i];
        if(obs.radius <= 0.0f) continue;
        float cx = obs.center.x;
        float cy = obs.center.y;
        // vector from sensor origin to obstacle center
        float vx = cx - line.x;
        float vy = cy - line.y;
        // check whether obstacle is in front of the sensor ray by projecting onto ray direction
        float proj = vx*dirX + vy*dirY;
        if(proj < 0.0f){
            // the center projects behind the sensor; still consider the obstacle if its
            // radius reaches the sensor (i.e. origin is inside the obstacle) — otherwise ignore
            float centerDistSq = vx*vx + vy*vy;
            if(centerDistSq > obs.radius * obs.radius) continue;
        }
        // b isnt needed in 2nd term since b=1
        float dist = fabs(a*cx + cy + c)/sqrt(a*a + b*b);
        // if(debugEnabled&&i==1){
        //     printf("sensorX: %.2f sensorY: %.2f\n", line.x, line.y);
        //     printf("a:%.2f , b:%.2f, c:%.2f\n", a, b, c);
        //     printf("Center(%.2f, %.2f) Radius: %.2f DistToRay: %.2f\n", cx, cy, obs.radius, dist);
        // }
        if(dist < obs.radius) return true;
    }
    return false;
}

bool lidarLocalizer::isLidarInvalid(lidar* ldr, Pose2d robotPose, int wall){
    /*----------------------------------*/
    /* Convert lidar ray to point slope */
    /*----------------------------------*/
    
    //find the lidar angle
    float lidarAngle = utils::wrapAngle360(robotPose.theta + ldr->relSensorPos.theta);
    float lidarAngleRad = utils::degToRad(lidarAngle);
    // direction vector for the lidar ray (unit length)
    const float dirX = cos(lidarAngleRad);
    const float dirY = sin(lidarAngleRad);
    //check for slope of infinity
    float m;
    float c = cos(lidarAngleRad);
    if(c == 0 ) m=1e7f; 
    else m = sin(lidarAngleRad) / c; // slope = tan(theta)
    //find the sensor global position
    float sx = robotPose.x + ldr->relSensorPos.x * cos(utils::degToRad(robotPose.theta)) - ldr->relSensorPos.y * sin(utils::degToRad(robotPose.theta));
    float sy = robotPose.y + ldr->relSensorPos.x * sin(utils::degToRad(robotPose.theta)) + ldr->relSensorPos.y * cos(utils::degToRad(robotPose.theta));

    Pose2d lidarLine(sx, sy, m);
    /*--------------------------------------*/
    /* Check both forms of lidar invalidity */
    /*--------------------------------------*/
    // printf("====\n");
    bool perp = doesLidarHitPerpWall(lidarLine, wall);
    bool blocked = isRayBlockedByObstacles(lidarLine, robotPose, dirX, dirY);
    // if(debugEnabled){
    //     printf("LidarAngle: %.1f m: %.1f sx: %.2f sy: %.2f wall: %d perp: %d blocked: %d\n", lidarAngle, m, sx, sy, wall, perp, blocked);
    // }
    return perp || blocked;
}

Point2d lidarLocalizer::getLidarDeltas(Pose2d odomPose){
    // printf("======\n");
    //determine which walls we're measuring against
    const float odomX = odomPose.x;
    const float odomY = odomPose.y;
    const bool xWall = odomX > 72.0f;
    const bool yWall = odomY > 72.0f;
    /*--------------------------------------*/
    /*    Figure out which lidars to use    */
    /*--------------------------------------*/
    // normalize heading to [0,360) to make bucket calculations stable during rapid rotation
    const float headingDeg = utils::wrapAngle360(odomPose.theta);
    //Use bucket method to determine which lidar is facing which wall
    const int direction = (int) floor((headingDeg+45)/90)%4;
    const lidar lidars[4] = {*frontLidar, *rightLidar, *backLidar, *leftLidar};
    lidar xlidar = lidars[xWall ? direction : (direction + 2) % 4];
    lidar ylidar = lidars[yWall ? (direction + 3) % 4 : (direction + 1) % 4];
    //check if either lidar is invalid, if so, return (0, 0, 0)
    // Compute which wall each lidar is actually hitting based on its global angle
    const float xLidarGlobalAngle = utils::wrapAngle360(headingDeg + xlidar.relSensorPos.theta);
    const float yLidarGlobalAngle = utils::wrapAngle360(headingDeg + ylidar.relSensorPos.theta);
    
    // Map angle to wall index: 0°->2(right), 90°->3(top), 180°->0(left), 270°->1(bottom)
    // Normalize angle to 0-360 and bucket into 90° increments
    const int xAngleBucket = ((int)floor((xLidarGlobalAngle + 45.0f) / 90.0f)) % 4;
    const int yAngleBucket = ((int)floor((yLidarGlobalAngle + 45.0f) / 90.0f)) % 4;
    // Mapping: bucket 0->2, 1->3, 2->0, 3->1
    const int wallMap[4] = {2, 3, 0, 1};
    const int xWallIdx = wallMap[xAngleBucket];
    const int yWallIdx = wallMap[yAngleBucket];
    
    const bool xLidarInvalid = isLidarInvalid(&xlidar, odomPose, xWallIdx);
    const bool yLidarInvalid = isLidarInvalid(&ylidar, odomPose, yWallIdx);
    // if(debugEnabled&&!xLidarInvalid){
    //     printf("Heading: %.1f, Direction: %d, xWall: %d\n", headingDeg, direction, xWall);
    //     printf("X Lidar relTheta: %.1f\n", xlidar.relSensorPos.theta);
    //     printf("X Lidar Invalid: %d\n", xLidarInvalid);
    //     printf("X Measured: %.1f\n", xlidar.sensor->objectDistance(vex::inches));
    // }
    if(xLidarInvalid || yLidarInvalid){
        return Pose2d(0, 0, 0);
    }
    /*--------------------------------------*/
    /*    Compute robot X/Y corrections     */
    /*  (without using sx/sy or odom X/Y)  */
    /*--------------------------------------*/
    //get heading in radians for trig functions
    const float headingRad = utils::degToRad(headingDeg);
    // X-facing lidar calculations
    const float relThetaX = xlidar.relSensorPos.theta;
    const float relThetaX_rad = utils::degToRad(relThetaX);
    const float xMeasured = xlidar.sensor->objectDistance(vex::inches);
    if(xMeasured>=393) return Pose2d(0,0,0); //common invalid reading
    const float xOffset = (xlidar.relSensorPos.y * cos(headingRad)) + (xlidar.relSensorPos.x * sin(headingRad));
    float xRotated = relThetaX+headingDeg;
    while(xRotated < -45) xRotated += 90;
    while(xRotated > 45) xRotated -= 90;
    const float xComponent = cos(utils::degToRad(xRotated)) * (xMeasured - xOffset);
    const float estimatedX = (xWall ? 144.0f-xComponent : 0.0f + xComponent);
    // if(debugEnabled){
    //     printf("[X] relThetaX: %.1f deg, xMeasured: %.2f, xXComp: %.2f, yXComp: %.2f, xWallDist: %.2f, estX: %.2f\n",
    //         xlidar.relSensorPos.theta, xMeasured, xXComponent, yXComponent, xWallDist, estimatedX);
    // }
    
    // Y-facing lidar calculations
    const float relThetaY = ylidar.relSensorPos.theta;
    const float relThetaY_rad = utils::degToRad(relThetaY);
    const float yMeasured = ylidar.sensor->objectDistance(vex::inches);
    if(yMeasured>=393) return Pose2d(0,0,0); //common invalid reading
    const float yOffset = (ylidar.relSensorPos.y * cos(headingRad)) + (ylidar.relSensorPos.x * sin(headingRad));
    float yRotated = relThetaY+headingDeg;
    while(yRotated < -45) yRotated += 90;
    while(yRotated > 45) yRotated -= 90;
    const float yComponent = cos(utils::degToRad(yRotated)) * (yMeasured - yOffset);
    const float estimatedY = (yWall ? 144.0f - yComponent : 0.0f + yComponent);
    // if(debugEnabled){
    //     printf("[Y] relThetaY: %.1f deg, yMeasured: %.2f, yOffset: %.2f, yRotated: %.2f, yComponent: %.2f, estY: %.2f\n",
    //         ylidar.relSensorPos.theta, yMeasured, yOffset, yRotated, yComponent, estimatedY);
    // }
    // if(debugEnabled){
    //     printf("xWallDist: %.1f, estimatedX: %.1f\n", xWallDist, estimatedX);
    //     printf("yWallDist: %.1f, estimatedY: %.1f\n", yWallDist, estimatedY);
    // }

    //Define bounds for clamping based on error threshold
    const float errorThreshIn = (utils::mmToInches(200.0f));
    float minXPos, maxXPos, minYPos, maxYPos;
    //X axis bounds
    if(xMeasured>errorThreshIn){
        minXPos = estimatedX*0.95f;
        maxXPos = estimatedX*1.05f;
    }
    else{
        minXPos = estimatedX - 0.6f;
        maxXPos = estimatedX + 0.6f;
    }
    //Y axis bounds
    if(yMeasured>errorThreshIn){
        minYPos = estimatedY*0.95f;
        maxYPos = estimatedY*1.05f;
    }
    else{
        minYPos = estimatedY - 0.6f;
        maxYPos = estimatedY + 0.6f;
    }
    //clamp estimated positions
    float clampedEstimatedX;
    float clampedEstimatedY;
    if(odomX < minXPos)      clampedEstimatedX = minXPos;
    else if(odomX > maxXPos) clampedEstimatedX = maxXPos;
    else                      clampedEstimatedX = odomX;
    if(odomY < minYPos)      clampedEstimatedY = minYPos;
    else if(odomY > maxYPos) clampedEstimatedY = maxYPos;
    else                      clampedEstimatedY = odomY;
    
//     if(debugEnabled){
//         if(estimatedX < 0.0f || estimatedX > 144.0f ||
//            estimatedY < 0.0f || estimatedY > 144.0f){
//         printf("Threshold: %.2f inches\n", errorThreshIn);
//         printf("X Measured: %.2f, Y Measured: %.2f\n", xMeasured, yMeasured);
//         printf("X Bounds: [%.2f, %.2f], Y Bounds: [%.2f, %.2f]\n", minXPos, maxXPos, minYPos, maxYPos);
//         printf("Clamped Estimated X: %.2f, Clamped Estimated Y: %.2f\n", clampedEstimatedX, clampedEstimatedY);
//         printf("Odom X: %.2f, Odom Y: %.2f\n", odomX, odomY);
//     }
// }
    // if(debugEnabled){
    //     if(estimatedX-odomX<-10){
    //         printf("estimatedX: %.2f, odomX: %.2f\n", estimatedX, odomX);
    //         printf("xWall: %d\n", xWall);
    //         printf("Lidar Angle: %.2f\n", xLidarGlobalAngle);
    //         printf("X Measured: %.2f\n", xMeasured);
    //         printf("X Bounds: [%.2f, %.2f]\n", minXPos, maxXPos);
    //     }
    // }
    // if(debugEnabled){
    //     printf("Delta X: %.2f, Delta Y: %.2f\n", clampedEstimatedX - odomPose.x, clampedEstimatedY - odomPose.y);
    // }
    // Return deltas (corrections) using clamped estimates
    // if(debugEnabled){
    //     if(clampedEstimatedX<0.0f || clampedEstimatedX>144.0f ||
    //        clampedEstimatedY<0.0f || clampedEstimatedY>144.0f){
    //         printf("WARNING: Clamped Estimated Position Out of Bounds! X: %.2f, Y: %.2f\n", clampedEstimatedX, clampedEstimatedY);
    //         printf("odomX: %.2f, odomY: %.2f\n, odomT: %.2f\n", odomPose.x, odomPose.y, odomPose.theta);
    //         printf("X Measured: %.2f, Y Measured: %.2f\n", xMeasured, yMeasured);
    //         printf("X Bounds: [%.2f, %.2f], Y Bounds: [%.2f, %.2f]\n", minXPos, maxXPos, minYPos, maxYPos);
    //         printf("EstimatedX: %.2f, EstimatedY: %.2f\n", estimatedX, estimatedY);
    //         printf("xWall: %d, yWall: %d\n", xWall, yWall);
    //         printf("Lidar Angles: X: %.2f, Y: %.2f\n", xLidarGlobalAngle, yLidarGlobalAngle);
    //     }
    // }
    return Point2d(clampedEstimatedX - odomPose.x,
                  clampedEstimatedY - odomPose.y);
}