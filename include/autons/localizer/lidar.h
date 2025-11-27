#pragma once
#include "vex.h"
#include "utils.h"
#include <cmath>

struct lidar{
    vex::distance* sensor;
    Pose2d relSensorPos;
    lidar(vex::distance* s, float ox, float oy, float otheta) :
        sensor(s),
        relSensorPos(ox, oy, otheta)
        {};
};

class lidarLocalizer{
    public:
        lidar* frontLidar;
        lidar* backLidar;
        lidar* leftLidar;
        lidar* rightLidar;
        vex::inertial* imu;
        struct Obstacle{
            Point2d center;
            float radius;
            Obstacle() : center(), radius(0) {}
            Obstacle(Point2d c, float r) : center(c), radius(r) {}
        };
        Obstacle obstacleA;
        Obstacle obstacleB;
        float perpWallTolIn; // tolerance for considering a measured point "on the wall"
        float distThreshIn;  // threshold distance (in) below which absolute error applies
        float absErrIn;      // absolute error (in) when <= distThreshIn
        float fieldMaxIn;    // field maximum coordinate (in)
        bool debugEnabled;    // when true, print debug information each cycle
        lidarLocalizer(lidar* fl, lidar* bl, lidar* ll, lidar* rl, vex::inertial* i, Point2d obsACenter, float obsARadius, Point2d obsBCenter, float obsBRadius,
            float perpWallTolIn_ = 3.0f, float distThreshMm_ = 200.0f, float absErrMm_ = 15.0f, float fieldMaxIn_ = 144.0f) :
            frontLidar(fl),
            backLidar(bl),
            leftLidar(ll),
            rightLidar(rl),
            imu(i),
            obstacleA(obsACenter, obsARadius),
            obstacleB(obsBCenter, obsBRadius),
            perpWallTolIn(perpWallTolIn_),
            distThreshIn(distThreshMm_ * 0.0393700787f),
            absErrIn(absErrMm_ * 0.0393700787f),
            fieldMaxIn(fieldMaxIn_),
            debugEnabled(true)
            {};
        bool isLidarInvalid(lidar* ldr, Pose2d robotPose, int wall);
        bool doesLidarHitPerpWall(Pose2d line, int wall);
        // check whether a lidar ray from (sx,sy) along direction (dirX,dirY) passes through any mirrored obstacle
        bool isRayBlockedByObstacles(Pose2d line, Pose2d robotPose, float dirX, float dirY);
        Point2d getLidarDeltas(Pose2d odomPose);
};