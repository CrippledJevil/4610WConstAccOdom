#include "localizer/lidar.h"

Pose2d lidarLocalizer::getLidarDeltas(Pose2d odomPose){
    //determine which walls we're measuring against
    bool xWall = odomPose.x > 72.0f;
    bool yWall = odomPose.y > 72.0f;
    //figure out which lidars to use
    float headingDeg = imu->heading();
    int direction = floor((headingDeg+45)/90);
    if(direction == 4) direction = 0;
    lidar lidars[4] = {*frontLidar, *rightLidar, *backLidar, *leftLidar};
    int xIndex = xWall ? direction : (direction + 2) % 4;
    int yIndex = yWall ? (direction + 3) % 4 : (direction + 1) % 4;
    // TODO LIST:
    // check if lidar hits perpendicular wall (find global sensor location, use angle to generate slope, find the wall intersection x/y value. If the x/y value is outside [0, 144] the lidar is invalid)
    // if lidar hits invalid wall, check the adjacent lidar that is not in use, only one will be in use.
    // check if lidar ray passes through obstacles (convert line from point (sensor global x/y) slope (find with global sensor angle) to ax+by+c=0, check distance from circle center to line d=|a*x_0+b*y_0+c|/sqrt(a*a+b*b) if less than radius, invalid), do not check other lidar
    // assuming we have 2 valid lidars, generate corners of bounding box (not sure if it will actually be rectangular might have weird angles), if the odom position is within the bounding box, return (0, 0, 0).
    // otherwise, find the angle between the center of the box and the odom position, move along that angle to the edge of the box, return the difference between that point and the odom position as the correction delta.
}