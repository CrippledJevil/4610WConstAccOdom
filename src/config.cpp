#include "../include/config.h"
// Initialize motion controllers
#include "autons/motionControllers/PIDs.h"

/*---------------------------------*/
/*       Drivetrain Control        */
/*---------------------------------*/ 

//left motors, right motors, controller, drive speed, turn speed, drive deadzone, turn deadzone
drive Drive = drive(&leftDrive, &rightDrive, &Controller, 1.0f, 1.0f, 5.0f, 5.0f);

/*---------------------------------*/
/*          Intake Modes           */
/*---------------------------------*/ 

// Intake parameters: vector of motorVal(speed, motor), vector of pneumaticVal(value, piston), control button
// If adding more modes, remember to add them to the intakeMgr initialization below and the Enum in config.h, LEAVE STOP MODE LAST

intakeSetting Intake(
    {
        {motorVal(100.0f, bottomStage600)},
        {motorVal(100.0f, bottomStage)},
        {motorVal(100.0f, topStage)}
    },
    {
        {pneumaticVal(false, hood)}
    },
    &Controller.ButtonR1
);

intakeSetting Outtake(
    {
        {motorVal(-100.0f, bottomStage600)},
        {motorVal(-100.0f, bottomStage)},
        {motorVal(-100.0f, topStage)}
    },
    {
        {pneumaticVal(false, hood)}
    },
    &Controller.ButtonL2
);

intakeSetting Scoring(
    {
        {motorVal(100.0f, bottomStage600)},
        {motorVal(100.0f, bottomStage)},
        {motorVal(100.0f, topStage)}
    },
    {
        {pneumaticVal(true, hood)},
    },
    &Controller.ButtonR2
);

intakeSetting Midscoring(
    {
        {motorVal(100.0f, bottomStage600)},
        {motorVal(100.0f, bottomStage)},
        {motorVal(10.0f, topStage)}
    },
    {
        {pneumaticVal(true, hood)},
    },
    &Controller.ButtonR2
);

intakeSetting Colorsort(
    {
        {motorVal(75.0f, bottomStage600)},
        {motorVal(100.0f, bottomStage)},
        {motorVal(100.0f, topStage)}
    },
    {
        {pneumaticVal(false, hood)}
    },
    &Controller.ButtonL1
);

intakeSetting Stop(
    {
        {motorVal(0.0f, bottomStage600)},
        {motorVal(0.0f, bottomStage)},
        {motorVal(0.0f, topStage)}
    },
    {
    },
    &Controller.ButtonA
);

intakeSetting intakeBottom(
    {
        {motorVal(100.0f, bottomStage600)},
        {motorVal(0.0f, bottomStage)},
        {motorVal(0.0f, topStage)}
    },
    {
        {pneumaticVal(false, hood)}
    },
    nullptr
);

intakeSetting outtakeBottom(
    {
        {motorVal(-60.0f, bottomStage600)},
        {motorVal(-100.0f, bottomStage)},
        {motorVal(0.0f, topStage)}
    },
    {
        {pneumaticVal(false, hood)}
    },
    nullptr
);

/*---------------------------------*/
/*         Intake Manager          */
/*---------------------------------*/ 

//Color Sort
colorSorter ColorSort = colorSorter(&colorSortIntake, 150, 300, 10, 50);

intakeMgr IntakeManager = intakeMgr(
    {
        Intake,
        Outtake,
        Scoring,
        Midscoring,
        Colorsort,
        intakeBottom,
        outtakeBottom,
        Stop,
    },
    &ColorSort,
    true,
    1000,
    &colorSortFlap
);

/*---------------------------------*/
/*        Pneumatic control        */
/*---------------------------------*/ 

pistonToggle LiftToggle = pistonToggle(&lift, &Controller.ButtonY);
pistonToggle WingToggle = pistonToggle(&wing, &Controller.ButtonRight);
pistonToggle TongueToggle = pistonToggle(&tongue, &Controller.ButtonB);
pistonToggle ColorSortFlapToggle = pistonToggle(&colorSortFlap, &Controller.ButtonX, true);
pistonToggle RakeToggle = pistonToggle(&rake, &Controller.ButtonDown);

/*---------------------------------*/
/*            Odom Pods            */
/*---------------------------------*/ 

odomPod verticalPod = odomPod(&vertical, 2, -0.25);
odomPod horizontalPod = odomPod(&horizontal, 2.75, -2.875);

/*---------------------------------*/
/*         Odometry Object         */
/*---------------------------------*/ 

odom Odometry = odom(&verticalPod, &horizontalPod, &imu);

/*---------------------------------*/
/*          Lidar Objects          */
/*---------------------------------*/ 

lidar frontL = lidar(&frontDistance, 5.125f, 3.125f, 0.0f);
lidar leftL = lidar(&leftDistance, -3.25f, 2.875f, 90.0f);
lidar backL = lidar(&backDistance, -5.375f, -4.5f, 180.0f);
lidar rightL = lidar(&rightDistance, 0.875f, -4.375f, 270.0f);

/*---------------------------------*/
/*      Lidar Localizer Object     */
/*---------------------------------*/ 

lidarLocalizer LidarLocalizer = lidarLocalizer(&frontL, &backL, &leftL, &rightL, &imu, 
    //Obstacles Point2d(centerX, centerY), radius
    //Matchloader
    Point2d(23.0f, 2.5f), 4.5f, 
    //long goal riser
    Point2d(23.0f, 47.5f), 7.5f
);

/*---------------------------------*/
/*        Localizer Object         */
/*---------------------------------*/

localizer Localizer = localizer(Odometry, LidarLocalizer, &imu, 5.0f);

/*---------------------------------*/
/*         Auton Selector          */
/*---------------------------------*/
char* autonLabels[] = {
    (char *)"Right Side 4+3",
    (char *)"Left Side 4+3",
    (char *)"Solo 3+3+9",
    (char *)"Skills",
    (char *)"Right Side Rush"
};

void (*autonFunctions[])(bool) = {
    &RightSide72,
    &LeftSide72,
    &Solo339,
    &Skills,
    &RightSideRush
};

autonSelector AutonSelector = autonSelector(&Brain, autonLabels, autonFunctions, 5);

/*---------------------------------*/
/*           PID Values            */
/*---------------------------------*/
float driveKP = 12.5f;
float driveKI = 0.0001f;
float driveKD = 75.0f;
float precision = 2.50f; //inches
float stoppingTime = 100; //in ms
float headingScale = 12.0f;

float timeout = 3000; //in ms

float turnKP = 2.25f;
float turnKI = 0.00305f;
float turnKD = 25.5f;
float tPrecision = 2.5f; //in degrees
float tstoppingTime = 300; //in ms

float pureBKP = 10.5f;
float pureBTK = 2.0f;
float pureMinLookahead = 0.0f; //inches
float pureMaxLookahead = 20.0f; //inches
float pureKLook = 20.0f;
float tStep = 0.01f;
float tMax = 0.95f;
/*---------------------------------*/
/*           END OF FILE           */
/*---------------------------------*/
