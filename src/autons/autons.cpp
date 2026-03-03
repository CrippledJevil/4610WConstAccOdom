#include "autons/autons.h"
using namespace PIDs;

//helper enum
enum IntakeModes{
    intake=0,
    outtake=1,
    topScoring=2,
    midScoring=3,
    slowMidScoring=4,
    intakeBottom=5,
    outtakeBottom=6,
    midScoringMedium=7,
    unjam=8,
    midScoringSolo=9,
    postSlowMidScore=10,
    stop=11
};

void testing(bool teamColor){
    PIDs::Localizer->setPos({0,0,0});
    PIDs::Localizer->startTracking();
    driveToPoint({4, 0}, 10, 100, 100, 2000, true, false);
}

void newLQuals(bool teamColor){
    vex::timer t;
    colorSorter tongueSorter = autonHelpers::initSorter(&colorSortTongue, 150, 255, 5, 30);
    PIDs::Localizer->setPos({57.5,23.5,180});
    PIDs::Localizer->startTracking();
    IntakeManager.intakeSet = intake;
    tongue.set(true);
    driveToPoint({27, 23.5}, 10, 90, 100, 1000, true, false);
    turnToAngle(270, 10, 80, 800, true, false, false);
    driveToPoint({26, 4}, 10, 50, 400, 1500, true, false);
    PIDs::leftDrive->spin(vex::fwd, 2, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 2, vex::volt);
    autonHelpers::loadFromMatchloader(&frontDistance, 7.0f, &tongueSorter, teamColor, 600, 0);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({24, 54}, 10, 50, 100, 1500, false, true);
    tongue.set(false);
    IntakeManager.intakeSet = topScoring;
    wait(800, vex::msec);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({24, 34}, 10, 80, 100, 1500, true, true);
    turnToAngle(0, 10, 100, 1500, true, false, false);
    IntakeManager.intakeSet = intake;
    autonHelpers::pistonDelay(&tongue, 41, true, true, true);
    driveToPoint({48, 48}, 10, 90, 100, 10000, true, false);
    turnToAngle(225, 10, 80, 800, true, false, false);
    driveToPoint({66, 66}, 10, 30, 100, 900, false, true);
    IntakeManager.intakeSet = midScoringMedium;
    tongue.set(false);
    vex::task::sleep(600);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    IntakeManager.intakeSet = intake;
    PIDs::precision = 1.0f;
    driveToPoint({36, 36}, 10, 70, 100, 1800, false, false);
    turnToAngle(90, 10, 100, 600, true, false, false);
    driveToPoint({36, 66}, 10, 50, 0, 800, true, false);
    turnToAngle(90, 10, 100, 600, true, false, false);
    driveToPoint({36, 66}, 10, 50, 0, 600, true, false);
    turnToAngle(0, 10, 60, 600, true, false, false);
    PIDs::leftDrive->stop(vex::brakeType::hold);
    PIDs::rightDrive->stop(vex::brakeType::hold);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
}

void newRQuals(bool teamColor){
    vex::timer t;
    colorSorter tongueSorter = autonHelpers::initSorter(&colorSortTongue, 150, 255, 5, 30);
    PIDs::Localizer->setPos({86.5,23.5,0});
    PIDs::Localizer->startTracking();
    IntakeManager.intakeSet = intake;
    tongue.set(true);
    driveToPoint({116.5, 21.75}, 10, 90, 100, 1000, true, false);
    turnToAngle(270, 10, 80, 800, true, false, false);
    driveToPoint({117, 5}, 10, 50, 100, 600, true, false);
    PIDs::leftDrive->spin(vex::fwd, 2, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 2, vex::volt);
    autonHelpers::loadFromMatchloader(&frontDistance, 7.0f, &tongueSorter, teamColor, 800, 0);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({114, 54}, 10, 50, 100, 1200, false, true);
    tongue.set(false);
    IntakeManager.intakeSet = topScoring;
    wait(1000, vex::msec); 
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    IntakeManager.intakeSet = intakeBottom;
    driveToPoint({113, 24}, 10, 80, 0, 1500, true, false);
    autonHelpers::pistonDelay(&tongue, 96, true, false, true);
    turnToAngle(135, 10, 100, 1500, true, false, false);
    driveToPoint({88, 49.5}, 10, 90, 100, 10000, true, false);
    tongue.set(false);
    driveToPoint({76, 60}, 10, 40, 100, 1300, true, false);
    IntakeManager.intakeSet = outtakeBottom;
    vex::task::sleep(1500);
    wing.set(false);
    PIDs::precision = 1.0f;
    driveToPoint({97, 36}, 10, 60, 100, 1500, true, true);
    PIDs::precision = 2.0f;
    turnToAngle(257, 10, 80, 800, true, false, false);
    driveToPoint({109.5, 62}, 10, 100, 0, 1700, true, true);
    turnToAngle(270, 10, 80, 600, true, false, false);
    PIDs::precision = 1.0f;
    driveToPoint({108, 67}, 10, 60, 100, 1500, true, true);
    driveToPoint({108, 64.5}, 10, 60, 100, 1500, true, true);
    PIDs::leftDrive->stop(vex::brakeType::hold);
    PIDs::rightDrive->stop(vex::brakeType::hold);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
}

void newSkills(bool teamColor){
    vex::timer t;
    PIDs::Localizer->setPos({55,20.5,104});
    PIDs::Localizer->startTracking();
    IntakeManager.intakeSet = intake;
    wing.set(true);
    autonHelpers::pistonDelay(&tongue, 52, true, false, true);
    driveToPoint({50.5, 45.5}, 10, 85, 100, 1000, true, false);
    turnToAngle(225, 10, 80, 800, true, false, false);
    driveToPoint({62, 56}, 10, 50, 100, 1150, false, true);
    IntakeManager.intakeSet = midScoringMedium;
    vex::task::sleep(600);
    IntakeManager.intakeSet = intake;
    driveToPoint({30, 25.5}, 10, 70, 100, 1100, false, false);
    turnToAngle(270, 10, 100, 600, true, false, false);
    driveToPoint({30, 3}, 10, 42, 100, 950, true, false);
    PIDs::leftDrive->spin(vex::fwd, 2, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 2, vex::volt);
    vex::task::sleep(1500);
    autonHelpers::LidarReset(rightL, false, frontL, false, true);
    driveToPoint({24, 20}, 10, 80, 0, 1000, false, true);
    std::cout << "Theta: " << PIDs::Localizer->getPos().theta << std::endl;
    turnToAngle(310, 10, 100, 700, true, false, false);
    driveToPoint({16, 42}, 10, 60, 0, 2000, false, true);
    turnToAngle(270, 10, 100, 1000, true, false, false);
    IntakeManager.intakeSet = stop;
    driveToPoint({14, 107}, 10, 70, 100, 1600, true, true);
    turnToAngle(0, 10, 100, 1000, true, false, false);
    tongue.set(true);
    autonHelpers::LidarReset(backL, false, leftL, true, true);
    PIDs::precision = 0.5f;
    driveToPoint({21.5, 115}, 10, 70, 0, 2000, true, false);
    PIDs::precision = 2.0f;
    turnToAngle(90, 10, 100, 600, true, false, false);
    driveToPoint({21.5, 88}, 10, 45, 100, 1000, true, true);
    IntakeManager.intakeSet = topScoring;
    PIDs::leftDrive->spin(vex::fwd, -2, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -2, vex::volt);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    vex::task::sleep(2000);
    driveToPoint({21.5, 120}, 20, 50, 0, 1000, false, false);
    turnToAngle(90, 10, 100, 600, true, false, false);
    IntakeManager.intakeSet = intake;
    driveToPoint({21, 144}, 10, 50, 80, 1000, false, false);
    PIDs::leftDrive->spin(vex::fwd, 1, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 1, vex::volt);
    vex::task::sleep(1500);
    autonHelpers::LidarReset(leftL, false, frontL, true, true);
    driveToPoint({21.5, 90}, 10, 50, 50, 1500, false, true);
    IntakeManager.intakeSet = topScoring;
    tongue.set(false);
    PIDs::leftDrive->spin(vex::fwd, -1, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -1, vex::volt);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    vex::task::sleep(1000);
    IntakeManager.intakeSet = unjam;
    vex::task::sleep(100);
    IntakeManager.intakeSet = topScoring;
    vex::task::sleep(1200);
    driveToPoint({36, 116}, 10, 50, 0, 1000, false, false);
    turnToAngle(52.5, 10, 60, 1000, false, false, false);
    driveToPoint({52.5, 134}, 10, 60, 10, 1000, false, false);
    turnToAngle(7, 10, 60, 1400, true, false, false);
    IntakeManager.intakeSet = intake;
    PIDs::leftDrive->spin(vex::fwd, 7, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 7, vex::volt);
    vex::task::sleep(2300);
    PIDs::leftDrive->stop(vex::brakeType::brake);
    PIDs::rightDrive->stop(vex::brakeType::brake);
    vex::task::sleep(500);
    PIDs::tkP = 2.2f;
    turnToAngle(0, 10, 100, 1500, true, false, false);
    PIDs::tkP = 1.925f;
    vex::task::sleep(100);
    autonHelpers::LidarReset(frontL, true, leftL, true, true);
    vex::task::sleep(100);
    driveToPoint({97, 114.5}, 10, 70, 70, 2000, true, true);
    turnToAngle(315, 10, 100, 600, true, false, false);
    driveToPoint({108, 108}, 10, 70, 50, 1500, true, false);
    turnToAngle(45, 10, 80, 1000, true, false, false);
    IntakeManager.intakeSet = stop;
    lift.set(true);
    driveToPoint({74, 66.5}, 10, 35, 47.5, 1100, false, true);
    tongue.set(false);
    PIDs::leftDrive->spin(vex::fwd, 0, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 0, vex::volt);
    IntakeManager.intakeSet = slowMidScoring;
    vex::task::sleep(2110);
    IntakeManager.intakeSet = postSlowMidScore;
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({128.5, 116}, 10, 50, 100, 2000, true, false);
    tongue.set(true);
    turnToAngle(90, 10, 100, 1400, true, false, false);
    IntakeManager.intakeSet = intake;
    driveToPoint({128.5, 150}, 10, 50, 0, 2200, true, false);
    PIDs::leftDrive->spin(vex::fwd, 2, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 2, vex::volt);
    vex::task::sleep(2000);
    Pose2d currentPos = PIDs::Localizer->getPos();
    PIDs::Localizer->setPos({currentPos.x, currentPos.y, utils::wrapAngle360(currentPos.theta - 180)});
    autonHelpers::LidarReset(rightL, false, frontL, false, true);
    driveToPoint({24, 20}, 10, 80, 0, 1000, false, true);
    std::cout << "Theta: " << PIDs::Localizer->getPos().theta << std::endl;
    turnToAngle(310, 10, 100, 700, true, false, false);
    driveToPoint({14, 44}, 10, 60, 0, 2000, false, true);
    turnToAngle(270, 10, 100, 1000, true, false, false);
    IntakeManager.intakeSet = stop;
    driveToPoint({12, 107}, 10, 70, 100, 1400, true, true);
    turnToAngle(0, 10, 100, 1000, true, false, false);
    tongue.set(true);
    autonHelpers::LidarReset(backL, false, leftL, true, true);
    PIDs::precision = 0.5f;
    driveToPoint({21.5, 115}, 10, 70, 0, 2000, true, false);
    PIDs::precision = 2.0f;
    turnToAngle(90, 10, 100, 600, true, false, false);
    driveToPoint({21.5, 88}, 10, 45, 100, 1000, true, true);
    IntakeManager.intakeSet = topScoring;
    PIDs::leftDrive->spin(vex::fwd, -2, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -2, vex::volt);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    vex::task::sleep(2000);
    driveToPoint({23, 120}, 20, 50, 0, 1000, false, false);
    turnToAngle(90, 10, 100, 600, true, false, false);
    IntakeManager.intakeSet = intake;
    driveToPoint({23, 144}, 10, 50, 80, 1000, false, false);
    PIDs::leftDrive->spin(vex::fwd, 1, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 1, vex::volt);
    vex::task::sleep(1500);
    autonHelpers::LidarReset(leftL, false, frontL, true, true);
    driveToPoint({21.5, 90}, 10, 50, 50, 1500, false, true);
    IntakeManager.intakeSet = topScoring;
    tongue.set(false);
    PIDs::leftDrive->spin(vex::fwd, -1, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -1, vex::volt);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    vex::task::sleep(1000);
    IntakeManager.intakeSet = unjam;
    vex::task::sleep(100);
    IntakeManager.intakeSet = topScoring;
    vex::task::sleep(1200);
    driveToPoint({36, 116}, 10, 50, 0, 1000, false, false);
    turnToAngle(56.5, 10, 60, 1000, false, false, false);
    driveToPoint({52.5, 137}, 10, 60, 10, 1000, false, false);
    turnToAngle(7, 10, 60, 1400, true, false, false);
    IntakeManager.intakeSet = intake;
    PIDs::leftDrive->spin(vex::fwd, 7.5, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 7.5, vex::volt);
    vex::task::sleep(900);
    PIDs::leftDrive->spin(vex::fwd, 6, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 6, vex::volt);
    vex::task::sleep(200);
    PIDs::leftDrive->stop(vex::brakeType::brake);
    PIDs::rightDrive->stop(vex::brakeType::brake);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
}

void rightSideHook(bool teamColor){
    vex::timer t;
    PIDs::Localizer->setPos({89,22,75});
    PIDs::Localizer->startTracking();
    autonHelpers::pistonDelay(&tongue, 92, true, true, true);
    IntakeManager.intakeSet = intake;
    driveToPoint({98, 48}, 10, 90, 100, 1000, false, false);
    turnToAngle(145, 10, 80, 800, true, false, false);
    driveToPoint({118, 33}, 20, 90, 100, 1300, false, true);
    turnToAngle(270, 10, 100, 600, true, false, false);
    driveToPoint({120, 50}, 10, 60, 100, 900, false, true);
    PIDs::leftDrive->spin(vex::fwd, -1, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -1, vex::volt);
    IntakeManager.intakeSet = topScoring;
    vex::task::sleep(1000);
    wing.set(false);
    turnToAngle(270, 10, 100, 1000, false);
    PIDs::precision = 1.0f;
    driveToPoint({103, 33.5}, 10, 60, 100, 1500, true, false);
    PIDs::precision = 2.0f;
    turnToAngle(250, 10, 80, 800, true, false, false);
    driveToPoint({107, 56}, 10, 100, 0, 2000, true, true);
    turnToAngle(270, 10, 80, 800, true, false, false);
    PIDs::precision = 1.0f;
    driveToPoint({108, 60}, 10, 50, 100, 1500, true, true);
    PIDs::leftDrive->stop(vex::brakeType::hold);
    PIDs::rightDrive->stop(vex::brakeType::hold);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
}

void leftSideHook(bool teamColor){
    vex::timer t;
    PIDs::Localizer->setPos({56,22.5,105});
    PIDs::Localizer->startTracking();
    IntakeManager.intakeSet = intake;
    autonHelpers::pistonDelay(&tongue, 52.5, true, false, true);
    driveToPoint({48, 48}, 10, 90, 100, 10000, false, false, false);
    turnToAngle(1535, 10, 80, 800, false, false, false);
    driveToPoint({26, 30}, 20, 90, 0, 1300, false, false);
    turnToAngle(270, 10, 100, 800, true, false, false);
    driveToPoint({24, 50}, 10, 60, 100, 900, false, true);
    PIDs::leftDrive->spin(vex::fwd, -1, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -1, vex::volt);
    IntakeManager.intakeSet = topScoring;
    tongue.set(false);
    vex::task::sleep(1000);
    PIDs::precision = 1.0f;
    driveToPoint({40, 35}, 10, 60, 100, 1500, true, false);
    PIDs::precision = 2.0f;
    turnToAngle(110, 10, 80, 800, true, false, false);
    driveToPoint({33, 58}, 10, 60, 0, 1000, true, false);
    turnToAngle(90, 10, 80, 800, true, false, false);
    PIDs::precision = 1.0f;
    driveToPoint({33, 64}, 10, 60, 0, 1000, true, false);
    turnToAngle(0, 10, 80, 800, true, false, false);
    PIDs::leftDrive->stop(vex::brakeType::hold);
    PIDs::rightDrive->stop(vex::brakeType::hold);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
}

void leftSide70(bool teamColor){
    vex::timer t;
    colorSorter tongueSorter = autonHelpers::initSorter(&colorSortTongue, 150, 255, 5, 30);
    PIDs::Localizer->setPos({56,22.5,105});
    PIDs::Localizer->startTracking();
    IntakeManager.intakeSet = intake;
    autonHelpers::pistonDelay(&tongue, 52.5, true, false, true);
    driveToPoint({46, 48}, 10, 90, 100, 1000, false, false);
    turnToAngle(225, 10, 100, 1000, false, false, false);
    driveToPoint({24, 24}, 10, 100, 100, 1000, false, false);
    turnToAngle(270, 10, 100, 1000);
    driveToPoint({24, 0}, 10, 40, 100, 700, false);
    autonHelpers::loadFromMatchloader(&frontDistance, 7.0f, &tongueSorter, teamColor, 500, 0);
    driveToPoint({24, 60}, 10, 100, 100, 700, false);
    IntakeManager.intakeSet = topScoring;
    vex::task::sleep(1200);
    PIDs::leftDrive->spin(vex::fwd, 5, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 5, vex::volt);
    vex::task::sleep(200);
    PIDs::leftDrive->spin(vex::fwd, -5, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -5, vex::volt);
    IntakeManager.intakeSet = intake;
}

void rightSide70(bool teamColor){
    vex::timer t;
    colorSorter tongueSorter = autonHelpers::initSorter(&colorSortTongue, 150, 255, 5, 30);
    PIDs::Localizer->setPos({89,22,75});
    PIDs::Localizer->startTracking();
    autonHelpers::pistonDelay(&tongue, 92, true, true, true);
    IntakeManager.intakeSet = intake;
    driveToPoint({98, 48}, 10, 90, 100, 1000, false, false);
    turnToAngle(315, 10, 100, 1000, false, false, false);
    driveToPoint({121, 24}, 10, 90, 100, 1000, false, false);
    turnToAngle(270, 10, 100, 800, true);
    driveToPoint({121.5, -2}, 10, 42.5, 100, 900, false);
    autonHelpers::loadFromMatchloader(&frontDistance, 7.0f, &tongueSorter, teamColor, 500, 0);
    vex::task::sleep(100);
    driveToPoint({118.75, 53}, 10, 60, 100, 800, false, true);
    IntakeManager.intakeSet = topScoring;
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    float a = t.time(vex::msec);
    turnToAngle(270, 0, 100, 1675, false);
    while(t.time(vex::msec)-a<1675)vex::task::sleep(5);
    PIDs::leftDrive->spin(vex::fwd, 5, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 5, vex::volt);
    vex::task::sleep(350);
    PIDs::leftDrive->spin(vex::fwd, -5, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -5, vex::volt);
    IntakeManager.intakeSet = intake;
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
}

void newSolo13(bool teamColor){
    vex::timer t;
    colorSorter tongueSorter = autonHelpers::initSorter(&colorSortTongue, 150, 255, 5, 30);
    PIDs::Localizer->setPos({86.5,23.5,0});
    PIDs::Localizer->startTracking();
    autonHelpers::allocateMem(20);
    IntakeManager.intakeSet = intake;
    tongue.set(true);
    driveToPoint({115, 21.75}, 10, 90, 100, 1000, true, false);
    turnToAngle(270, 10, 80, 800, true, false, false);
    driveToPoint({115.5, 1}, 10, 52, 100, 650, true, false);
    PIDs::leftDrive->spin(vex::fwd, 2, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 2, vex::volt);
    autonHelpers::loadFromMatchloader(&frontDistance, 7.0f, &tongueSorter, teamColor, 500, 0);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({114.5, 54}, 10, 50, 100, 1500, false, true);
    tongue.set(false);
    IntakeManager.intakeSet = topScoring;
    wait(700, vex::msec); 
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({115.5,24}, 10, 80, 0, 1500, true, true);
    turnToAngle(145, 10, 100, 700, true, false, false);
    IntakeManager.intakeSet = intake;
    autonHelpers::pistonDelay(&tongue, 104, true, false, true);
    driveToPoint({93.5, 44}, 10, 90, 100, 10000, true, false);
    autonHelpers::pistonDelay(&tongue, 90, true, false, false);
    autonHelpers::pistonDelay(&tongue, 58, true, false, true);
    turnToAngle(180, 10, 80, 800, true, false, false);
    driveToPoint({49, 44.5}, 10, 90, 100, 10000, true, false);
    turnToAngle(215, 10, 80, 800, true, false, false);
    driveToPoint({67.5, 62}, 10, 40, 100, 1000, false, true);
    IntakeManager.intakeSet = midScoringSolo;
    tongue.set(false);
    vex::task::sleep(800);
    IntakeManager.intakeSet = intake;
    driveToPoint({26.25, 18}, 10, 70, 100, 1200, false, false);
    tongue.set(true);
    turnToAngle(270, 10, 100, 600, true, false, false);
    driveToPoint({26.25, -5}, 10, 50, 0, 650, true, false);
    PIDs::leftDrive->spin(vex::fwd, 2, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 2, vex::volt);
    autonHelpers::loadFromMatchloader(&frontDistance, 7.0f, &tongueSorter, teamColor, 625, 0);
    driveToPoint({23.75, 54}, 10, 50, 100, 1500, false, true);
    tongue.set(false);
    IntakeManager.intakeSet = topScoring;
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
}

void drivePIDTuning(){
    PIDs::Localizer->setPos({96,0,90});
    PIDs::Localizer->startTracking();
    driveToPoint({96, 36}, 10, 100, 100, 10000, true, false, true);
    while(true){
        wing.set(true);
        vex::task::sleep(100);
        wing.set(false);
        vex::task::sleep(100);
    }
    std::cout << "Drive PID Test Complete" << std::endl;
}

void turnPIDTuning(){
    turnToAngle(90, 5, 100, 5000, true, false, true);
}