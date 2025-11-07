#pragma once
#include "subsystems/drive.h"
#include "subsystems/pistonToggle.h"
#include "subsystems/intakeMgr.h"
#include "localizer/odom.h"
#include "localizer/lidar.h"
#include "localizer/localizer.h"
#include "autonSelector.h"
#include "autons.h"
#include "vex.h"
#include "devices.h"

extern drive Drive;

extern intakeMgr IntakeManager;

extern pistonToggle WingToggle;
extern pistonToggle TongueToggle;
extern pistonToggle LiftToggle;

extern autonSelector AutonSelector;

extern odom Odometry;