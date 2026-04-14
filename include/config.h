#pragma once
#include "subsystems/drive.h"
#include "subsystems/pistonToggle.h"
#include "subsystems/intakeMgr.h"
#include "subsystems/colorSort.h"
#include "subsystems/pistonHold.h"
#include "autons/localizer/odom.h"
#include "autons/localizer/lidar.h"
#include "autons/autonSelector.h"
#include "autons/autons.h"
#include "autons/motionControllers/PIDs.h"
#include "vex.h"
#include "devices.h"
#include "subsystems/wings.h"

extern drive Drive;

extern modifierToggle ScoreHeight;
extern modifierToggle MidScoreSpeed;

extern IntakeMgr IntakeManager;

extern pistonToggle backWingToggle;
extern Wings WingToggle;
// extern pistonHold WingHold;
extern pistonToggle TongueToggle;
extern pistonToggle midGoalDescoreToggle;

extern autonSelector AutonSelector;

extern odom Odometry;

extern lidar frontL;
extern lidar backL;
extern lidar rightL;
extern lidar leftL;

extern float driveKP;
extern float driveKI;
extern float driveKD;

extern float turnKP;
extern float turnKI;
extern float turnKD;

extern float precision;
extern float tPrecision;

extern float stoppingTime;
extern float tstoppingTime;

extern float headingScale;

extern float timeout;

extern float pureBKP;
extern float pureBTK;
extern float pureMinLookahead;
extern float pureMaxLookahead;
extern float pureKLook;
extern float tStep;
extern float tMax;