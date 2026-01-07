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
    Pose2d pos = Odometry.getPos();
    Controller.Screen.print("X: %.1f Y: %.1f, T: %.1f", pos.x, pos.y, pos.theta);
    wait(100, msec);
  }
}

void pre_auton(void) {
  std::cout << "\033[2J\033[1;1H";
  std::cout <<"=============================" << std::endl;
  imu.calibrate();
  vex::wait(100, vex::msec);
  while(imu.isCalibrating()) {
    Controller.Screen.clearScreen();
    Controller.Screen.setCursor(1,1);
    Controller.Screen.print("Calibrating IMU");
    wait(100, msec);
  }
  Controller.Screen.clearScreen();
  cordThread = vex::thread(controllerCords);
  PIDs::init(&leftDrive, &rightDrive, &imu, &Odometry, timeout);
  PIDs::initDrive(driveKP, driveKI, driveKD, precision, stoppingTime, headingScale);
  PIDs::initTurn(turnKP, turnKI, turnKD, tPrecision, tstoppingTime);
  PIDs::initPure(pureBKP, pureBTK, pureMinLookahead, pureMaxLookahead, pureKLook, tStep, tMax);
  AutonSelector.runSelector();
}

void autonomous(void) {
  RightSideRush(false);
}

void usercontrol(void) {
  leftDrive.setStopping(vex::coast);
  rightDrive.setStopping(vex::coast);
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
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);
  pre_auton();
  while (true) {
    wait(100, msec);
  }
}
