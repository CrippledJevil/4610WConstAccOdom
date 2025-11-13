#include "../include/config.h"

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
        {pneumaticVal(true, hood)}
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
        {pneumaticVal(true, hood)}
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
        {pneumaticVal(false, hood)},
    },
    &Controller.ButtonR2
);

intakeSetting Midscoring(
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
/*        Pneumatic control        */
/*---------------------------------*/ 

pistonToggle LiftToggle = pistonToggle(&lift, &Controller.ButtonY);
pistonToggle WingToggle = pistonToggle(&wing, &Controller.ButtonX);
pistonToggle TongueToggle = pistonToggle(&tongue, &Controller.ButtonB);

/*---------------------------------*/
/*           END OF FILE           */
/*---------------------------------*/
//for now still gotta do config for auton stuffs lmao it aint over