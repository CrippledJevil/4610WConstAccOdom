#pragma once
#include "subsystems/drive.h"
#include "subsystems/pistonToggle.h"
#include "subsystems/intakeMgr.h"
#include "subsystems/colorSort.h"
#include "autons/localizer/odom.h"
#include "autons/localizer/lidar.h"
#include "autons/localizer/localizer.h"
#include "autons/autonSelector.h"
#include "autons/autons.h"
#include "vex.h"
#include "devices.h"

extern drive Drive;

extern intakeMgr IntakeManager;

extern pistonToggle WingToggle;
extern pistonToggle TongueToggle;
extern pistonToggle LiftToggle;
extern pistonToggle ColorSortFlapToggle;
extern pistonToggle RakeToggle;

extern autonSelector AutonSelector;

extern odom Odometry;
extern localizer Localizer;