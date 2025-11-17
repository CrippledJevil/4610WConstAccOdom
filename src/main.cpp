#include "vex.h"
#include "config.h"
#include "devices.h"

using namespace vex;

competition Competition;

void pre_auton(void) {
  AutonSelector.runSelector();
}

void autonomous(void) {
  AutonSelector.runAuton();
}

void usercontrol(void) {
  std::cout <<"=============================" << std::endl;
  imu.calibrate();
  while(imu.isCalibrating()) {
    Controller.Screen.clearScreen();
    Controller.Screen.setCursor(1,1);
    Controller.Screen.print("Calibrating IMU");
    wait(100, msec);
  }
  Controller.Screen.clearScreen();
  Drive.startDriveControl();
  Localizer.startTracking();
  IntakeManager.startDriveControl();
  LiftToggle.startDriveControl();
  WingToggle.startDriveControl();
  TongueToggle.startDriveControl();
  while (1) {
    Controller.Screen.clearScreen();
    Controller.Screen.setCursor(1,1);
    Pose2d pos = Localizer.getPos();
    wait(100, msec);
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
