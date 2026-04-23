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
  hood.set(false);
  frontWing.set(true);
  Controller.Screen.setCursor(1,1);
  Controller.Screen.print("Calibrating IMU");
  // bool calibrateGood = false;
  // float currentPos;
  // while(calibTime < 500 || calibrateGood) {
  //   calibrateGood = false;
  //   calibTime = 0;
  //   initTime = vex::timer::system();
  //   while(imu.isCalibrating()) {
  //     wait(100, msec);
  //   }
  //   calibTime = vex::timer::system() - initTime;
  //   currentPos = imu.heading();
  //   vex::task::sleep(200);
  //   if(fabs(currentPos-imu.heading())<5) calibrateGood = true;
  // }
  imu.calibrate();
  while (imu.isCalibrating())vex::this_thread::sleep_for(100);
  
  Controller.Screen.clearScreen();
  Controller.Screen.setCursor(2,1);
  Controller.Screen.print("IMU Calibrated!");
  cordThread = vex::thread(controllerCords);
  PIDs::init(&leftDrive, &rightDrive, &imu, &Odometry, timeout);
  PIDs::initDrive(driveKP, driveKI, driveKD, precision, stoppingTime, headingScale);
  PIDs::initTurn(turnKP, turnKI, turnKD, tPrecision, tstoppingTime);
  PIDs::initPure(pureBKP, pureBTK, pureMinLookahead, pureMaxLookahead, pureKLook, tStep, tMax);
  IntakeManager.startIntakeControl();
  IntakeManager.startUnjammer();
  // Load last auton as default before selection
  int lastAuton = Brain.SDcard.loadfile("lastAuton.txt", (uint8_t *)&AutonSelector.autonChoice, sizeof(AutonSelector.autonChoice));
  AutonSelector.autonChoice = (lastAuton == sizeof(AutonSelector.autonChoice)) ? AutonSelector.autonChoice : 0;
  // Load last team color
  int lastColor = Brain.SDcard.loadfile("teamColor.txt", (uint8_t *)&AutonSelector.teamColor, sizeof(AutonSelector.teamColor));
  if (lastColor != sizeof(AutonSelector.teamColor)) AutonSelector.teamColor = true; // default to red
  vex::thread selectorThread = vex::thread([]{ AutonSelector.runSelector(); });
}

void autonomous(void) {
  AutonSelector.stopSelector();
  AutonSelector.runAuton();
}

void usercontrol(void) {
  Odometry.setPos({0, 0, 90});
  Odometry.startTracking();
  // ensure the unjam thread isn't running during driver control
  IntakeManager.stopUnjammer();
  Drive.startDriveControlSplit();
  IntakeManager.startDriverIntakeControl();
  midGoalDescoreToggle.startDriveControl();
  TongueToggle.startDriveControl();
  WingToggle.startDriveControl();
  // backWingToggle.startDriveControl();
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
