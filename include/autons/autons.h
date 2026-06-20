#pragma once
#include "utils.h"
#include "autons/motionControllers/PIDs.h"
#include "autons/autonHelpers.h"
#include "devices.h"
#include "vex.h"
#include "config.h"
#include <iostream>

extern void LeftSide72(bool teamColor);
// extern void RightSide72(bool teamColor);
extern void drivePIDTuning();
extern void turnPIDTuning();
extern void testing(bool teamColor);
extern void newSolo13(bool teamColor);
extern void counterSolo13(bool teamColor);
extern void leftSide63(bool teamColor);
extern void rightSide63(bool teamColor);
extern void rightSide4Push(bool teamColor);
extern void leftSide4Push(bool teamColor);
extern void fastLeftSide43(bool teamColor);
extern void counterSolo15(bool teamColor);
extern void fourGoalSolo(bool teamColor);
extern void counterLeftSide(bool teamColor);
extern void leftSide70(bool teamColor);
extern void rightSideQuals(bool teamColor);
extern void leftSideQuals(bool teamColor);
extern void rightSide70(bool teamColor);
extern void newSkills(bool teamColor);
extern void leftSideQualsPush(bool teamColor);