#include "vex.h"
#include "config.h"

using namespace vex;

competition Competition;

void pre_auton(void) {
  
}

void autonomous(void) {
  
}

void usercontrol(void) {
  // motor L1 = motor(PORT1, ratio6_1, false);
  // motor L2 = motor(PORT7, ratio6_1, false);
  // motor L3 = motor(PORT3, ratio6_1, false);
  // motor R1 = motor(PORT4, ratio6_1, false);
  // motor R2 = motor(PORT5, ratio6_1, false);
  // motor R3 = motor(PORT6, ratio6_1, false);
  // motor intake = motor(PORT11, ratio6_1, true);
  // motor intakemini = motor(PORT2, ratio18_1, false);
  // motor intaketop = motor(PORT10, ratio18_1, true);
  // controller Controller = controller();
  //a
  Drive.startDriveControl();
  IntakeManager.startDriveControl();
  WingToggle.startDriveControl();
  TongueToggle.startDriveControl();
  while (1) {
    // L1.spin(fwd, (Controller.Axis3.position()+Controller.Axis1.position())*0.12, volt);
    // L2.spin(fwd, (Controller.Axis3.position()+Controller.Axis1.position())*0.12, volt);
    // L3.spin(fwd, (Controller.Axis3.position()+Controller.Axis1.position())*0.12, volt);
    // R1.spin(fwd, (Controller.Axis3.position()-Controller.Axis1.position())*0.12, volt);
    // R2.spin(fwd, (Controller.Axis3.position()-Controller.Axis1.position())*0.12, volt);
    // R3.spin(fwd, (Controller.Axis3.position()-Controller.Axis1.position())*0.12, volt);
    // intake.spin(reverse, ((Controller.ButtonR1.pressing()*12)-Controller.ButtonL1.pressing()*12), volt);
    // intakemini.spin(reverse, ((Controller.ButtonR1.pressing()*12)-Controller.ButtonL1.pressing()*12), volt);
    // intaketop.spin(reverse, ((Controller.ButtonR1.pressing()*12)-Controller.ButtonL2.pressing()*12), volt);
    wait(20, msec);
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
