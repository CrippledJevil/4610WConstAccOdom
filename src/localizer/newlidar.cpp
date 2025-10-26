#include "localizer/lidar.h"

bool lidarLocalizer::doesLidarHitPerpWall(Pose2d line, int wall){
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

bool lidarLocalizer::isRayBlockedByObstacles(Pose2d line, Pose2d robotPose){
    //convert point slope to standard form Ax+By+C=0
    float a = -line.theta;
    float b = 1;    
    float c = (line.theta*line.x - line.y);
    //grab obstacle info from class
    lidarLocalizer::Obstacle obsList[2] = { obstacleA, obstacleB };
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
        // b isnt needed in 2nd term since b=1
        float dist = fabs(a*cx + cy + c)/sqrt(a*a + b*b);
        if(dist < obs.radius) return true;
    }
    return false;
}

bool lidarLocalizer::isLidarInvalid(lidar* ldr, Pose2d robotPose, int wall){
    /*----------------------------------*/
    /* Convert lidar ray to point slope */
    /*----------------------------------*/
    
    //find the lidar angle
    float lidarAngle = robotPose.theta + ldr->relSensorPos.theta;
    float lidarAngleRad = utils::degToRad(lidarAngle);
    //check for slope of infinity
    if(cos(lidarAngleRad) == 0 ) return false; 

    float m = sin(lidarAngleRad) / cos(lidarAngleRad); // slope = tan(theta)
    //find the sensor global position
    float sx = robotPose.x + ldr->relSensorPos.x * cos(utils::degToRad(robotPose.theta)) - ldr->relSensorPos.y * sin(utils::degToRad(robotPose.theta));
    float sy = robotPose.y + ldr->relSensorPos.x * sin(utils::degToRad(robotPose.theta)) + ldr->relSensorPos.y * cos(utils::degToRad(robotPose.theta));

    /*--------------------------------------*/
    /* Check both forms of lidar invalidity */
    /*--------------------------------------*/
    return doesLidarHitPerpWall(Pose2d(sx, sy, m), wall) || isRayBlockedByObstacles(Pose2d(sx, sy, m), robotPose);
}

Pose2d lidarLocalizer::getLidarDeltas(Pose2d odomPose){
    //determine which walls we're measuring against
    bool xWall = odomPose.x > 72.0f; //true
    bool yWall = odomPose.y > 72.0f; //false
    /*--------------------------------------*/
    /*    Figure out which lidars to use    */
    /*--------------------------------------*/
    float headingDeg = odomPose.theta;
    //Use bucket method to determine which lidar is facing which wall
    int direction = floor((headingDeg+45)/90);
    if(direction == 4) direction = 0;
    lidar lidars[4] = {*frontLidar, *rightLidar, *backLidar, *leftLidar};
    lidar xlidar = lidars[xWall ? direction : (direction + 2) % 4];
    lidar ylidar = lidars[yWall ? (direction + 1) % 4 : (direction + 3) % 4];
    //check if either lidar is invalid, if so, return (0, 0, 0)
    if(isLidarInvalid(&xlidar, odomPose, xWall ? 2 : 0) || isLidarInvalid(&ylidar, odomPose, yWall ? 3 : 1)){
        return Pose2d(0, 0, 0);
    }
    /*--------------------------------------*/
    /*         Create Bounding Box          */
    /*--------------------------------------*/
    
    // TODO LIST:
    // assuming we have 2 valid lidars, generate corners of bounding box (not sure if it will actually be rectangular might have weird angles), if the odom position is within the bounding box, return (0, 0, 0).
    // otherwise, find the angle between the center of the box and the odom position, move along that angle to the edge of the box, return the difference between that point and the odom position as the correction delta.
}