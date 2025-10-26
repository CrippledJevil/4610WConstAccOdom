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
            Pose2d center;
            float radius;
            Obstacle() : center(), radius(0) {}
            Obstacle(Pose2d c, float r) : center(c), radius(r) {}
        };
        // two unique obstacles (each mirrored into 4 quadrants)
        Obstacle obstacleA;
        Obstacle obstacleB;
        // tunable parameters (defaults shown are typical values)
        float perpWallTolIn; // tolerance for considering a measured point "on the wall"
        float distThreshIn;  // threshold distance (in) below which absolute error applies
        float absErrIn;      // absolute error (in) when <= distThreshIn
        float fieldMaxIn;    // field maximum coordinate (in)
    bool debugEnabled;    // when true, print debug information each cycle

        lidarLocalizer(lidar* fl, lidar* bl, lidar* ll, lidar* rl, vex::inertial* i,
            float perpWallTolIn_ = 3.0f, float distThreshMm_ = 200.0f, float absErrMm_ = 15.0f, float fieldMaxIn_ = 144.0f, bool debugEnabled_ = false) :
            frontLidar(fl),
            backLidar(bl),
            leftLidar(ll),
            rightLidar(rl),
            imu(i),
            obstacleA(),
            obstacleB(),
            perpWallTolIn(perpWallTolIn_),
            distThreshIn(distThreshMm_ * 0.0393700787f),
            absErrIn(absErrMm_ * 0.0393700787f),
            fieldMaxIn(fieldMaxIn_),
            debugEnabled(debugEnabled_)
            {};
        // constructor that accepts two obstacle definitions (center in inches and radius in inches)
        lidarLocalizer(lidar* fl, lidar* bl, lidar* ll, lidar* rl, vex::inertial* i, Pose2d obsACenter, float obsARadius, Pose2d obsBCenter, float obsBRadius,
            float perpWallTolIn_ = 3.0f, float distThreshMm_ = 200.0f, float absErrMm_ = 15.0f, float fieldMaxIn_ = 144.0f, bool debugEnabled_ = false) :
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
            debugEnabled(debugEnabled_)
            {};
        // check whether a lidar ray from (sx,sy) to (mx,my) passes through any mirrored obstacle
        bool isRayBlockedByObstacles(float sx, float sy, float mx, float my);
        Pose2d getLidarDeltas(Pose2d odomPose);
};