#include "vex.h"
#include "config.h"
#include "autons/autons.h"
#include "devices.h"
using namespace vex;

competition Competition;

vex::thread cordThread;

void controllerCords(){
  while(true){
    Controller.Screen.setCursor(1,1);
    Controller.Screen.clearLine();
    Pose2d pos = Odometry.getPos();
    Controller.Screen.print("X: %.1f Y: %.1f, T: %.1f", pos.x, pos.y, pos.theta);
    wait(100, msec);
  }
}

void pre_auton(void) {
  std::cout << "\033[2J\033[1;1H";
  std::cout <<"=============================" << std::endl;
  int initTime = 0;
  int calibTime = 0;
  Controller.Screen.setCursor(1,1);
  Controller.Screen.print("Calibrating IMU");
  while(calibTime < 2000) {
    calibTime = 0;
    initTime = vex::timer::system();
    while(imu.isCalibrating()) {
      wait(100, msec);
    }
    calibTime = vex::timer::system() - initTime;
  }
  Controller.Screen.setCursor(2,1);
  Controller.Screen.print("IMU Calibrated!");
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
  Drive.startDriveControlSplit();
  IntakeManager.startDriverIntakeControl();
  LiftToggle.startDriveControl();
  TongueToggle.startDriveControl();
  WingToggle.startDriveControl();
  while (1) {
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
