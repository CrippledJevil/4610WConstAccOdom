#include "vex.h"
#include "config.h"
#include "devices.h"

using namespace vex;

competition Competition;

void pre_auton(void) {
}

void autonomous(void) {
}

void usercontrol(void) {
  Drive.startDriveControl();
  IntakeManager.startDriveControl();
  LiftToggle.startDriveControl();
  WingToggle.startDriveControl();
  TongueToggle.startDriveControl();
  while (1) {
    wait(50, msec);
  }
}

int main() {
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);
  pre_auton();
  while (true) {
    wait(100, msec);
  }
}
