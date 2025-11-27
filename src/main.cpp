#include "vex.h"
#include "config.h"
#include "autons/autons.h"
#include "devices.h"
using namespace vex;

competition Competition;

vex::thread cordThread;
void controllerCords(){
  while(true){
    Controller.Screen.clearScreen();
    Controller.Screen.setCursor(1,1);
    Pose2d pos = Localizer.getPose();
    Controller.Screen.print("X: %.1f Y: %.1f, T: %.1f", pos.x, pos.y, pos.theta);
    wait(100, msec);
  }
}

void pre_auton(void) {
  std::cout <<"=============================" << std::endl;
  imu.calibrate();
  while(imu.isCalibrating()) {
    Controller.Screen.clearScreen();
    Controller.Screen.setCursor(1,1);
    Controller.Screen.print("Calibrating IMU");
    wait(100, msec);
  }
  Controller.Screen.clearScreen();
  AutonSelector.runSelector();
}

void autonomous(void) {
  cordThread = vex::thread(controllerCords);
  Localizer.setPos({12,24,0});
  Localizer.startTracking();
  // // AutonSelector.runAuton();
  turnPIDTuning();
}

void usercontrol(void) {
  Drive.startDriveControlSplit();
  IntakeManager.startDriveControl();
  LiftToggle.startDriveControl();
  WingToggle.startDriveControl();
  TongueToggle.startDriveControl();
  ColorSortFlapToggle.startDriveControl();
  RakeToggle.startDriveControl();
  while (1) {
    // Controller.Screen.clearScreen();
    // Controller.Screen.setCursor(1,1);
    // Pose2d pos = Localizer.getPos();
    // Controller.Screen.print("X: %.1f Y: %.1f, T: %.1f", pos.x, pos.y, pos.theta);
    // Controller.Screen.setCursor(2,1);
    // Controller.Screen.print("Heading: %.1f", imu.heading(vex::degrees));
    // Controller.Screen.setCursor(3,1);
    // Controller.Screen.print("r: %.1f p: %.1f, y: %.1f", imu.roll(vex::degrees), imu.pitch(vex::degrees), imu.yaw(vex::degrees));
    wait(100, msec);
  }
}

int main() {
  PIDs::init(driveKP, driveKI, driveKD, precision, turnKP, turnKI, turnKD, tPrecision, &leftDrive, &rightDrive, &imu, &Localizer);
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);
  pre_auton();
  while (true) {
    wait(100, msec);
  }
}
