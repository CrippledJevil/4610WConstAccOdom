#include "../include/config.h"

/*---------------------------------*/
/*                                 */
/*       Drivetrain Control        */
/*                                 */
/*---------------------------------*/ 

//left motors, right motors, controller, drive speed, turn speed, drive deadzone, turn deadzone
drive Drive = drive(&leftDrive, &rightDrive, &Controller, 1.0f, 1.0f, 5.0f, 5.0f);

/*---------------------------------*/
/*                                 */
/*         Intake Manager          */
/*                                 */
/*---------------------------------*/ 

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
    &Controller.ButtonL1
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

intakeSetting Topscoring(
    {
        {motorVal(100.0f, bottomStage600)},
        {motorVal(100.0f, bottomStage)},
        {motorVal(100.0f, topStage)}
    },
    {
        {pneumaticVal(true, hood)},
        {pneumaticVal(true, lift)}
    },
    &Controller.ButtonR1
);

intakeSetting Midscoring(
    {
        {motorVal(100.0f, bottomStage600)},
        {motorVal(100.0f, bottomStage)},
        {motorVal(100.0f, topStage)}
    },
    {
        {pneumaticVal(true, hood)},
        {pneumaticVal(false, lift)}
    },
    &Controller.ButtonR2
);

intakeSetting Colorsort(
    {
        {motorVal(75.0f, bottomStage600)},
        {motorVal(75.0f, bottomStage)},
        {motorVal(100.0f, topStage)}
    },
    {
        {pneumaticVal(false, hood)}
    },
    &Controller.ButtonUp
);

intakeSetting Stop(
    {
        {motorVal(0.0f, bottomStage600)},
        {motorVal(0.0f, bottomStage)},
        {motorVal(0.0f, topStage)}
    },
    {
        {pneumaticVal(false, hood)}
    },
    &Controller.ButtonA
);

/*---------------------------------*/
/*         Intake Manager          */
/*---------------------------------*/ 

intakeMgr IntakeManager = intakeMgr(
    {
        Intake,
        Outtake,
        Topscoring,
        Midscoring,
        Colorsort,
        Stop
    }
);

/*---------------------------------*/
/*                                 */
/*        Pneumatic control        */
/*                                 */
/*---------------------------------*/ 

pistonToggle WingToggle = pistonToggle(&wing, &Controller.ButtonY);
pistonToggle TongueToggle = pistonToggle(&tongue, &Controller.ButtonDown);

/*---------------------------------*/
/*                                 */
/*            Odometry             */
/*                                 */
/*---------------------------------*/ 

/*---------------------------------*/
/*            Odom Pods            */
/*---------------------------------*/ 

odomPod verticalPod = odomPod(&vertical, 2, 2);
odomPod horizontalPod = odomPod(&horizontal, 2, 2);

/*---------------------------------*/
/*         Odometry Object         */
/*---------------------------------*/ 

odom Odometry = odom(&verticalPod, &horizontalPod, &imu);