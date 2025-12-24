#include "autons/autons.h"
using namespace PIDs;

void testing(bool teamColor) {
    autonHelpers::initLocal(48, 8, 90);
    Point2d path1[4] = {{48, 8}, {48, 22}, {60, 36}, {72, 36}};
    followBezier(path1, 10, 50, 50, 10000);
}

void LeftSide72(bool teamColor) {

}

void RightSide72(bool teamColor) {
    vex::timer t;
    colorSorter tongueSorter = autonHelpers::initSorter(&colorSortTongue, 150, 255, 5, 30);
    autonHelpers::pistonDelay(&tongue, 35, false, true);
    colorSortFlap.set(true);
    lift.set(true);
    autonHelpers::initLocal(90.5, 22.25, 80);
    IntakeManager.intakeSet = intakeValues::intakebottom;
    driveToPoint({96, 46}, 10, 85, 100, 1000, true, false );
    driveToPoint({97, 48.5}, 10, 40, 100, 200, true, true);
    turnToAngle(135, 5, 75, 1000, true, false);
    tongue.set(false);
    driveToPoint({74.5, 45.5}, 10, 85, 0, 700, true, false);
    IntakeManager.intakeSet = intakeValues::outtakebottom;
    vex::this_thread::sleep_for(1100);
    IntakeManager.intakeSet = intakeValues::intake;
    driveToPoint({123, 28}, 10, 100, 100, 1200, true, true);
    tongue.set(true);
    driveToPoint({123, 28}, 10, 90, 100, 900, true, true);
    turnToAngle(270, 10, 75, 950, true, false);
    driveToPoint({123, 6}, 10, 40, 0, 1000, true, false);
    PIDs::leftDrive->spin(vex::fwd, 3, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 3, vex::volt);
    autonHelpers::loadFromMatchloader(&frontDistance, 7.0f, &tongueSorter, teamColor, 1500, 0);
    // colorSortFlap.set(false);
    // vex::task::sleep(400);
    PIDs::leftDrive->stop();
    PIDs::rightDrive->stop();
    IntakeManager.intakeSet = intakeValues::outtake;
    vex::this_thread::sleep_for(350);
    IntakeManager.intakeSet = intakeValues::intakebottom;
    hood.set(true);
    driveToPoint({123, 52}, 10, 90, 20, 1000, true, true);
    turnToAngle(270, 10, 75, 600, true, false);
    tongue.set(false);
    IntakeManager.intakeSet = intakeValues::topScoring;
    PIDs::leftDrive->spin(vex::fwd, -3, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -3, vex::volt);
    vex::task::sleep(1200);
    std::cout << "Auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({121, 42}, 10, 90, 100, 700, false, false);
    turnToAngle(utils::angleBetweenPoints(PIDs::Localizer->getPose(), {113, 40}), 5, 100, 500, true, false);
    driveToPoint({113, 40}, 10, 90, 100, 500, true, false);
    turnToAngle(83, 5, 100, 800, true, false);
    rake.set(true);
    PIDs::leftDrive->spin(vex::fwd, 4.5, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 4.5, vex::volt);
    vex::task::sleep(1400);
    PIDs::leftDrive->stop(vex::brakeType::hold);
    PIDs::rightDrive->stop(vex::brakeType::hold);
    std::cout << "Auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    // Autonomous code for Right Side 72-point routine
}

void RightSideRush(bool teamColor) {
    vex::timer t;
    colorSorter tongueSorter = autonHelpers::initSorter(&colorSortTongue, 150, 255, 5, 30);
    autonHelpers::pistonDelay(&tongue, 35, false, true);
    colorSortFlap.set(true);
    lift.set(true);
    autonHelpers::initLocal(90.5, 22.25, 80);
    IntakeManager.intakeSet = intakeValues::intake;
    driveToPoint({96, 46}, 10, 85, 100, 1000, true, false);
    driveToPoint({114, 28}, 10, 100, 100, 900, true, true);
    driveToPoint({114, 28}, 10, 90, 100, 600, true, true);
    turnToAngle(270, 10, 75, 950, true, false);
    driveToPoint({114, 6}, 10, 40, 0, 1000, true, false);
    PIDs::leftDrive->spin(vex::fwd, 3, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 3, vex::volt);
    autonHelpers::loadFromMatchloader(&frontDistance, 7.0f, &tongueSorter, teamColor, 1500, 0);

    // driveToPoint({123, 6}, 10, 40, 0, 1000, true, false, false);
    // PIDs::leftDrive->spin(vex::fwd, 3, vex::volt);
    // PIDs::rightDrive->spin(vex::fwd, 3, vex::volt);
    // loadFromMatchloader(&frontDistance, 7.0f, &sorter, teamColor, 1500, 0);
    
    // colorSortFlap.set(false);
    // vex::task::sleep(400);
    PIDs::leftDrive->stop();
    PIDs::rightDrive->stop();
    IntakeManager.intakeSet = intakeValues::outtake;
    vex::this_thread::sleep_for(100);
    IntakeManager.intakeSet = intakeValues::intakebottom;
    hood.set(true);
    driveToPoint({120.5, 52}, 10, 90, 20, 900, true, true);
    turnToAngle(270, 10, 75, 600, true, false);
    tongue.set(false);
    IntakeManager.intakeSet = intakeValues::topScoring;
    PIDs::leftDrive->spin(vex::fwd, -3, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -3, vex::volt);
    vex::task::sleep(1400);
    driveToPoint({120.5, 40}, 10, 50, 0, 300, false, false);
    IntakeManager.intakeSet = intakeValues::intake;
    driveToPoint({120.5, 52}, 10, 50, 0, 1000, true, true);
    PIDs::leftDrive->spin(vex::fwd, -8, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -8, vex::volt);
    std::cout << "Auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    // Autonomous code for Right Side 72-point routine
}

void Solo339(bool teamColor) {
    vex::timer t;
    colorSorter tongueSorter = autonHelpers::initSorter(&colorSortTongue, 150, 255, 5, 30);
    autonHelpers::pistonDelay(&tongue, 35, false, true);
    colorSortFlap.set(true);
    lift.set(true);
    autonHelpers::initLocal(90.5, 22.25, 80);
    IntakeManager.intakeSet = intakeValues::intakebottom;
    driveToPoint({96, 46}, 10, 90, 100, 850, true, false);
    driveToPoint({97, 48.5}, 10, 50, 100, 200, true, true);
    turnToAngle(135, 5, 85, 800, true, false);
    tongue.set(false);
    driveToPoint({74.5, 45.5}, 10, 90, 0, 700, true, false);
    IntakeManager.intakeSet = intakeValues::outtakebottom;
    vex::this_thread::sleep_for(950);
    IntakeManager.intakeSet = intakeValues::intake;
    driveToPoint({122, 28}, 10, 100, 100, 1200, true, true);
    tongue.set(true);
    driveToPoint({122, 28}, 10, 90, 100, 900, true, true);
    turnToAngle(270, 10, 85, 950, true, false);
    driveToPoint({122, 6}, 10, 40, 0, 1000, true, false);
    PIDs::leftDrive->spin(vex::fwd, 3, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 3, vex::volt);
    autonHelpers::loadFromMatchloader(&frontDistance, 7.0f, &tongueSorter, teamColor, 900, 0);
    // colorSortFlap.set(false);
    // vex::task::sleep(400);
    PIDs::leftDrive->stop();
    PIDs::rightDrive->stop();
    IntakeManager.intakeSet = intakeValues::outtake;
    vex::this_thread::sleep_for(350);
    IntakeManager.intakeSet = intakeValues::intakebottom;
    hood.set(true);
    driveToPoint({124, 52}, 10, 90, 20, 1000, true, true);
    turnToAngle(270, 10, 85, 300, true, false);
    tongue.set(false);
    IntakeManager.intakeSet = intakeValues::topScoring;
    PIDs::leftDrive->spin(vex::fwd, -3, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -3, vex::volt);
    vex::task::sleep(900);
    std::cout << "Auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({123, 42}, 10, 100, 100, 600, false, false);
    turnToAngle(175, 15, 100, 450, false, false);
    autonHelpers::pistonDelay(&tongue, 78, true, false);
    lift.set(false);
    std::cout<<lift.value()<<std::endl;
    driveToPoint({44, 58}, 10, 90, 100, 1300, true, false);
    driveToPoint({48, 48}, 10, 50, 100, 400, true, false);
    turnToAngle(225, 5, 100, 800, true, false);
    driveToPoint({72, 72}, 10, 65, 100, 600, true, true);
    PIDs::leftDrive->spin(vex::fwd, -5.5, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -5.5, vex::volt);
    lift.set(false);
    IntakeManager.intakeSet = intakeValues::midScoring;
    std::cout << "Auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    while(t.time(vex::msec) < 15000) {
        vex::this_thread::sleep_for(5);
    }
    IntakeManager.intakeSet = intakeValues::stop;
    // Autonomous code for Right Side 72-point routine
}

void Skills(bool teamColor) {
    PIDs::Localizer->setPos({65,28,123.5});
    PIDs::Localizer->startTracking();
    IntakeManager.intakeSet = intakeValues::intake;
    lift.set(false);
    autonHelpers::pistonDelay(&tongue, 60, true, false);
    driveToPoint({56, 45}, 5, 85, 100, 10000, true, false, false);
    turnToAngle(225, 5, 100, 800, true, false, false);
    driveToPoint({65, 65}, 20, 40, 0, 1500, false, true, false);
    IntakeManager.intakeSet = intakeValues::midScoring;
    vex::task::sleep(1500);
    IntakeManager.intakeSet = intakeValues::intake;
    Point2d pathToMatchloadOne[4] = {{60, 60}, {36, 46}, {20.5, 40}, {20.5, 18}};
    followBezier(pathToMatchloadOne, 10, 50, 60, 10000, 0.8, 0, 20, 15, false, false, true);
    turnToAngle(270, 5, 100, 1200, true, false, false);
    PIDs::leftDrive->spin(vex::fwd, 3, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 3, vex::volt);
    vex::task::sleep(1500);
    PIDs::leftDrive->stop();
    PIDs::rightDrive->stop();
    Point2d pathOutOfMatchload[4] = {{21.5, 18}, {21.5, 20}, {12, 25}, {12, 72}};
    followBezier(pathOutOfMatchload, 10, 50, 60, 10000, 0.95, 0, 20, 7.5, false, true, true);
}

void drivePIDTuning(){
    PIDs::Localizer->setPos({96,48,90});
    PIDs::Localizer->startTracking();
    driveToPoint({96, 24}, 10, 100, 100, 10000, true, true, true);
    std::cout << "Drive PID Test Complete" << std::endl;
}

void turnPIDTuning(){
    turnToAngle(90, 5, 100, 5000, true, false);
}