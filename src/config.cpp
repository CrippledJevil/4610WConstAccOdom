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

modifierToggle MidScoreSpeed = modifierToggle(Controller.ButtonLeft, true);

// Intake parameters: vector of motorVal(speed, motor), vector of pneumaticVal(value, piston), control button
// If adding more modes, remember to add them to the intakeMgr initialization below and the Enum in config.h, LEAVE STOP MODE LAST

intakeSetting Intake(
    {
        {motorVal(100.0f, bottomStage)},
        {motorVal(100.0f, topStage)},
    },
    {
        {pneumaticVal(true, hood)},
        {pneumaticVal(true, lift)},
    },
    &Controller.ButtonR1
);

intakeSetting Outtake(
    {
        {motorVal(-80.0f, bottomStage)},
        {motorVal(-100.0f, topStage)},
    },
    {
        {pneumaticVal(true, hood)},
        {pneumaticVal(true, lift)},
    },
    &Controller.ButtonL2
);

intakeSetting TopScoring(
    {
        {motorVal(100.0f, bottomStage)},
        {motorVal(100.0f, topStage)},
    },
    {
        pneumaticVal(false, hood),
        {pneumaticVal(true, lift)}
    },
    &Controller.ButtonR2
);

intakeSetting Midscoring(
    {
        {motorVal(100.0f, bottomStage)},
        {motorVal(100.0f, topStage)},
    },
    {
        {pneumaticVal(false, lift)}
    },
    &Controller.ButtonL1,
    {
        modifierVal(true, MidScoreSpeed)
    }
);

intakeSetting SlowMidScoring(
    {
        {motorVal(100.0f, bottomStage)},
        {motorVal(40.0f, topStage)},
    },
    {
        {pneumaticVal(true, hood)},
        {pneumaticVal(false, lift)}
    },
    &Controller.ButtonL1,
    {
        modifierVal(false, MidScoreSpeed)
    }
);

intakeSetting postSlowMidScore(
    {
        {motorVal(100.0f, bottomStage)},
        {motorVal(-100.0f, topStage)},
    },
    {
        {pneumaticVal(false, lift)}
    },
    nullptr
);

intakeSetting Stop(
    {
        {motorVal(0.0f, bottomStage)},
        {motorVal(0.0f, topStage)},
    },
    {
    },
    nullptr
);

intakeSetting IntakeBottom(
    {
        {motorVal(100.0f, bottomStage)},
        {motorVal(-100.0f, topStage)},
    },
    {
        {pneumaticVal(true, hood)},
        {pneumaticVal(true, lift)}

    },
    nullptr
);

intakeSetting OuttakeBottom(
    {
        {motorVal(-55.0f, bottomStage)},
        {motorVal(-100.0f, topStage)},
    },
    {
        {pneumaticVal(true, hood)},
        {pneumaticVal(true, lift)}
    },
    nullptr
);

intakeSetting MidscoringMedium(
    {
        {motorVal(100.0f, bottomStage)},
        {motorVal(30.0f, topStage)},
    },
    {
        {pneumaticVal(false, lift)}
    },
    nullptr
);

intakeSetting unJam(
    {
        {motorVal(-100.0f, bottomStage)},
        {motorVal(-100.0f, topStage)},
    },
    {
    },
    nullptr
);

intakeSetting soloMid(
    {
        {motorVal(100.0f, bottomStage)},
        {motorVal(40.0f, topStage)},
    },
    {
        {pneumaticVal(false, lift)},
    },
    nullptr
);

/*---------------------------------*/
/*         Intake Manager          */
/*---------------------------------*/

IntakeMgr IntakeManager = IntakeMgr(
    {
        Intake,
        Outtake,
        TopScoring,
        Midscoring,
        SlowMidScoring,
        IntakeBottom,
        OuttakeBottom,
        MidscoringMedium,
        unJam,
        soloMid,
        postSlowMidScore,
        Stop
    }
);

/*---------------------------------*/
/*        Pneumatic control        */
/*---------------------------------*/

pistonToggle TongueToggle = pistonToggle(&tongue, &Controller.ButtonB);
pistonToggle WingToggle = pistonToggle(&wing, &Controller.ButtonDown);
pistonToggle DescorePistake = pistonToggle(&descorePistake, &Controller.ButtonRight);

/*---------------------------------*/
/*            Odom Pods            */
/*---------------------------------*/

odomPod verticalPod = odomPod(&vertical, 2.75, 0.375f);
odomPod horizontalPod = odomPod(&horizontal, 2, 0.5f);

/*---------------------------------*/
/*         Odometry Object         */
/*---------------------------------*/

odom Odometry = odom(&verticalPod, &horizontalPod, &imu);

/*---------------------------------*/
/*          Lidar Objects          */
/*---------------------------------*/

lidar frontL = lidar(&frontDistance, 5.5f, -3.5f, 0.0f);
lidar leftL = lidar(&leftDistance, 0.5f, 5.0f, 90.0f);
lidar backL = lidar(&backDistance, 3.75f, -4.625f, 180.0f);
lidar rightL = lidar(&rightDistance, 2.0f, -5.0f, 270.0f);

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
    &newRQuals,
    &newLQuals,
    &newSolo13,
    &newSkills,
    &rightSideHook
};

autonSelector AutonSelector = autonSelector(&Brain, autonLabels, autonFunctions, 8);

/*---------------------------------*/
/*           PID Values            */
/*---------------------------------*/
float driveKP = 5.0f;
float driveKI = 0.00f;
float driveKD = 22.0f;
float precision = 2.0f; //inches
float stoppingTime = 25; //in ms
float headingScale = 12.0f;

float timeout = 3000; //in ms

float turnKP = 1.925f;
float turnKI = 0.0f;
float turnKD = 20.0f;
float tPrecision = 2.5f; //in degrees
float tstoppingTime = 50; //in ms

float pureBKP = 10.5f;
float pureBTK = 3.5f;
float pureMinLookahead = 0.0f; //inches
float pureMaxLookahead = 20.0f; //inches
float pureKLook = 20.0f;
float tStep = 0.001f;
float tMax = 0.95f;
/*---------------------------------*/
/*           END OF FILE           */
/*---------------------------------*/
