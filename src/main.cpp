#include "main.h"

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
  int initTime = 0;
  int calibTime = 0;
  hood.set(true);
  wing.set(true);
  Controller.Screen.setCursor(1,1);
  Controller.Screen.print("Calibrating IMU");
  bool calibrateGood = false;
  float currentPos;
  while(calibTime < 500 || !calibrateGood) {
    calibrateGood = false;
    calibTime = 0;
    initTime = vex::timer::system();
    while(imu.isCalibrating()) {
      wait(100, msec);
    }
    calibTime = vex::timer::system() - initTime;
    currentPos = imu.heading();
    vex::task::sleep(200);
    if(fabs(currentPos-imu.heading())<5) calibrateGood = true;
  }
  Controller.Screen.clearScreen();
  Controller.Screen.setCursor(2,1);
  Controller.Screen.print("IMU Calibrated!");
  cordThread = vex::thread(controllerCords);
  PIDs::init(&leftDrive, &rightDrive, &imu, &Odometry, timeout);
  PIDs::initDrive(driveKP, driveKI, driveKD, precision, stoppingTime, headingScale);
  PIDs::initTurn(turnKP, turnKI, turnKD, tPrecision, tstoppingTime);
  PIDs::initPure(pureBKP, pureBTK, pureMinLookahead, pureMaxLookahead, pureKLook, tStep, tMax);
  IntakeManager.startUnjammer();
  AutonSelector.runSelector();
}

void autonomous(void) {
  AutonSelector.runAuton();
}

void usercontrol(void) {
  Odometry.setPos({0, 0, 90});
  Odometry.startTracking();
  // IntakeManager.unjammerActive = false;
  // Drive.startDriveControlSplit();
  IntakeManager.startDriverIntakeControl();
  IntakeManager.startUnjammer();           // now safe to start after VEX OS is up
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
