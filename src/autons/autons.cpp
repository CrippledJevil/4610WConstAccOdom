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
    midScoringSolo=8,
    postSlowMidScore=9,
    stop=10
};

void testing(bool teamColor){
    PIDs::Localizer->setPos({0,0,0});
    PIDs::Localizer->startTracking();
    driveToPoint({4, 0}, 10, 100, 100, 2000, true, false);
}

void rightSide63(bool teamColor){
    autonHelpers::allocateMem(20);
    vex::timer t;
    colorSorter tongueSorter = autonHelpers::initSorter(&colorSortTongue, 150, 255, 5, 30);
    PIDs::Localizer->setPos({89,22,75});
    PIDs::Localizer->startTracking();
    IntakeManager.intakeSet = intake;
    wing.set(false);
    autonHelpers::pistonDelay(&tongue, 92, true, true, true);
    autonHelpers::pistonDelay(&tongue, 103, true, true, false);
    autonHelpers::pistonDelay(&tongue, 110, true, true, true);
    driveToPoint({101, 50}, 10, 90, 100, 1000, false, false);
    turnToAngle(55, 10, 90, 800, false, false, false);
    driveToPoint({112.75, 58.5}, 10, 90, 100, 950, false, false);
    vex::task::sleep(200);
    turnToAngle(75, 10, 90, 800, false, false, false);
    driveToPoint({112.5, 40}, 10, 90, 100, 1000, false, true);
    turnToAngle(200, 10, 90, 800, false, false, false);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    PIDs::leftDrive->spin(vex::fwd, -11, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -12, vex::volt);
    while(PIDs::Localizer->getPos().theta < 250) vex::task::sleep(5);
    PIDs::leftDrive->spin(vex::fwd, -5, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -5, vex::volt);
    IntakeManager.intakeSet = topScoring;
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    vex::task::sleep(300);
    Point2d newPos = autonHelpers::LidarPoint(leftL, true, frontL, false, true);
    newPos.y=40.5;
    PIDs::Localizer->setPos({newPos.x, newPos.y, PIDs::Localizer->getPos().theta});
    vex::task::sleep(800);
    driveToPoint({117, 20}, 10, 90, 100, 1500, false, false);
    IntakeManager.intakeSet = intake;
    driveToPoint({117, 8}, 10, 50, 100, 1800, false, false);
    autonHelpers::loadFromMatchloader(&frontDistance, 7.0f, &tongueSorter, teamColor, 600, 0);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({117, 24}, 10, 90, 100, 1500, false, true);
    turnToAngle(135, 10, 100, 1000, true, false, false);
    tongue.set(false);
    driveToPoint({93.5, 50.5}, 10, 70, 100, 1000, true, false);
    wing.set(true);
    IntakeManager.intakeSet = outtake;
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    vex::task::sleep(1200);
    driveToPoint({104, 40.75}, 10, 100, 100, 1700, true, true);
    turnToAngle(253, 10, 100, 600, true, false, false);
    driveToPoint({109, 62}, 10, 65, 100, 1200, true, true);
    PIDs::leftDrive->stop(vex::brakeType::hold);
    PIDs::rightDrive->stop(vex::brakeType::hold);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
}

void leftSide63(bool teamColor){
    autonHelpers::allocateMem(20);
    vex::timer t;
    colorSorter tongueSorter = autonHelpers::initSorter(&colorSortTongue, 150, 255, 5, 30);
    PIDs::Localizer->setPos({56,22.5,105});
    PIDs::Localizer->startTracking();
    IntakeManager.intakeSet = intake;
    wing.set(false);
    autonHelpers::pistonDelay(&tongue, 52.5, true, false, true);
    autonHelpers::pistonDelay(&tongue, 48, true, false, false);
    autonHelpers::pistonDelay(&tongue, 35, true, false, true);
    driveToPoint({45, 50}, 10, 90, 100, 1000, false, false);
    turnToAngle(125, 10, 90, 800, false, false, false);
    driveToPoint({31.25, 58.5}, 10, 90, 100, 950, false, false);
    vex::task::sleep(200);
    turnToAngle(105, 10, 90, 800, false, false, false);
    driveToPoint({31.5, 40}, 10, 90, 100, 1000, false, true);
    turnToAngle(340, 10, 90, 800, false, false, false);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    PIDs::leftDrive->spin(vex::fwd, -11, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -12, vex::volt);
    while(PIDs::Localizer->getPos().theta < 180) vex::task::sleep(5);
    while(PIDs::Localizer->getPos().theta > 290) vex::task::sleep(5);
    PIDs::leftDrive->spin(vex::fwd, -5, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -5, vex::volt);
    IntakeManager.intakeSet = topScoring;
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    vex::task::sleep(300);
    Point2d newPos = autonHelpers::LidarPoint(rightL, false, frontL, false, true);
    newPos.y=40.5;
    PIDs::Localizer->setPos({newPos.x, newPos.y, PIDs::Localizer->getPos().theta});
    vex::task::sleep(800);
    driveToPoint({25.25, 20}, 10, 90, 100, 1500, false, false);
    IntakeManager.intakeSet = intake;
    driveToPoint({25.25, 10}, 10, 45, 100, 1800, false, false);
    autonHelpers::loadFromMatchloader(&frontDistance, 7.0f, &tongueSorter, teamColor, 600, 0);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({24, 24}, 10, 90, 100, 1500, false, true);
    turnToAngle(218, 10, 100, 600, false, false, false);
    driveToPoint({56, 55}, 10, 80, 100, 1700, false, true);
    driveToPoint({64.5, 62}, 10, 50, 100, 1000, false, true);
    tongue.set(false);
    wing.set(true);
    IntakeManager.intakeSet = midScoringMedium;
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    vex::task::sleep(1000);
    driveToPoint({39.5, 40.75}, 10, 70, 100, 1700, false, false);
    turnToAngle(107, 10, 100, 600, true, false, false);
    driveToPoint({34.5, 66}, 10, 65, 0, 1200, true, false);
    turnToAngle(0, 10, 65, 500, true, false, false);
    PIDs::leftDrive->stop(vex::brakeType::hold);
    PIDs::rightDrive->stop(vex::brakeType::hold);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
}

void rightSide4Push(bool teamColor){
    vex::timer t;
    colorSorter tongueSorter = autonHelpers::initSorter(&colorSortTongue, 150, 255, 5, 30);
    PIDs::Localizer->setPos({89,22,75});
    PIDs::Localizer->startTracking();
    autonHelpers::pistonDelay(&tongue, 92, true, true, true);
    IntakeManager.intakeSet = intake;
    driveToPoint({95.75, 46.75}, 22, 100, 100, 1000, false, false);
    turnToAngle(138, 15, 100, 600, false, false, false);
    driveToPoint({109, 41.5}, 20, 100, 100, 500, true, true);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    PIDs::leftDrive->spin(vex::fwd, -12, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -1, vex::volt);
    while(PIDs::Localizer->getPos().theta < 245) vex::task::sleep(5);
    PIDs::leftDrive->spin(vex::fwd, -4, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -12, vex::volt);
    IntakeManager.intakeSet = topScoring;
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    vex::task::sleep(200);
    Point2d newPos = autonHelpers::LidarPoint(leftL, true, frontL, false, true);
    newPos.y=40.5;
    PIDs::Localizer->setPos({newPos.x, newPos.y, PIDs::Localizer->getPos().theta});
    vex::task::sleep(400);
    driveToPoint({120, 28}, 35, 100, 100, 1500, false, false);
    turnToAngle(305, 17, 100, 400, false, false, false);
    driveToPoint({111.5, 54}, 10, 100, 100, 2000, false, true);
    // driveToPoint({107.5, 36}, 10, 100, 100, 625, true, false);
    // turnToAngle(225, 14, 100, 400, false, false, false);
    // driveToPoint({111, 54}, 10, 100, 100, 2000, false, true);
    PIDs::leftDrive->stop(vex::brakeType::coast);
    PIDs::rightDrive->stop(vex::brakeType::coast);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    vex::task::sleep(200);
    turnToAngle(0, 10, 100, 100000, false, false, false);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
}

void leftSide4Push(bool teamColor){
    autonHelpers::allocateMem(20);
    vex::timer t;
    colorSorter tongueSorter = autonHelpers::initSorter(&colorSortTongue, 150, 255, 5, 30);
    PIDs::Localizer->setPos({56,22.5,105});
    PIDs::Localizer->startTracking();
    autonHelpers::pistonDelay(&tongue, 52, true, false, true);
    IntakeManager.intakeSet = intake;
    driveToPoint({48, 45.75}, 22, 100, 100, 1000, false, false);
    turnToAngle(75, 10, 100, 1000, false, false, false);
    driveToPoint({41.75, 38.75}, 10, 100, 100, 750, false, true);
    turnToAngle(340, 10, 80, 1100, false, false, false);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    PIDs::leftDrive->spin(vex::fwd, -9, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -12, vex::volt);
    while(PIDs::Localizer->getPos().theta < 180) vex::task::sleep(5);
    while(PIDs::Localizer->getPos().theta > 290) vex::task::sleep(5);
    PIDs::leftDrive->spin(vex::fwd, -3, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -3, vex::volt);
    IntakeManager.intakeSet = topScoring;
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    vex::task::sleep(300);
    Point2d newPos = autonHelpers::LidarPoint(rightL, false, frontL, false, true);
    newPos.y=40.5;
    PIDs::Localizer->setPos({newPos.x, newPos.y, PIDs::Localizer->getPos().theta});
    tongue.set(false);
    vex::task::sleep(300);
    driveToPoint({35, 36}, 10, 60, 100, 1500, false, false);
    turnToAngle(130, 10, 100, 600, false, false, false);
    driveToPoint({33, 55.5}, 10, 100, 100, 2000, false, false);
    PIDs::leftDrive->stop(vex::brakeType::coast);
    PIDs::rightDrive->stop(vex::brakeType::coast);
    vex::task::sleep(200);
    turnToAngle(0, 10, 100, 250, false, false, false);
    PIDs::leftDrive->stop(vex::brakeType::hold);
    PIDs::rightDrive->stop(vex::brakeType::hold);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
}

void fastLeftSide43(bool teamColor){
    vex::timer t;
    colorSorter tongueSorter = autonHelpers::initSorter(&colorSortTongue, 150, 255, 5, 30);
    PIDs::Localizer->setPos({53.75,23.5,180});
    PIDs::Localizer->startTracking();
    IntakeManager.intakeSet = intake;
    tongue.set(true);
    wing.set(false);
    driveToPoint({26.5, 24}, 25, 100, 100, 950, false, false);
    turnToAngle(270, 28, 100, 700, false, false, false);
    driveToPoint({26.5, 2}, 25, 60, 100, 500, false, false);
    PIDs::leftDrive->spin(vex::fwd, 2, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 2, vex::volt);
    autonHelpers::loadFromMatchloader(&frontDistance, 7.0f, &tongueSorter, teamColor, 400, 0);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({28, 40}, 12.5, 100, 100, 1000, false, true);
    tongue.set(false);
    PIDs::leftDrive->spin(vex::fwd, -6, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -6, vex::volt);
    IntakeManager.intakeSet = topScoring;
    wait(950, vex::msec);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({25, 33.75}, 15, 80, 100, 1500, false, false);
    turnToPoint({51, 45.5}, 15, 100, 1500, false, false, false);
    IntakeManager.intakeSet = intake;
    autonHelpers::pistonDelay(&tongue, 45.25, true, true, true);
    driveToPoint({53, 43.5}, 12, 90, 100, 10000, false, false);
    turnToAngle(225, 12, 80, 800, false, false, false);
    driveToPoint({69, 61}, 12, 50, 100, 800, false, true);
    PIDs::leftDrive->spin(vex::fwd, -3, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -3, vex::volt);
    vex::task::sleep(75);
    IntakeManager.intakeSet = midScoringMedium;
    tongue.set(false);
    wing.set(true);
    vex::task::sleep(600);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    IntakeManager.intakeSet = intake;
    PIDs::precision = 1.0f;
    driveToPoint({46.5, 38}, 12, 70, 100, 1700, false, false);
    turnToAngle(108, 15, 100, 600, false, false, false);
    driveToPoint({36.5, 61}, 20, 65, 0, 1100, false, false);
    driveToPoint({38.5, 60}, 10, 65, 0, 1100, false, false);
    turnToAngle(0, 10, 65, 400, false, false, false);
    PIDs::leftDrive->stop(vex::brakeType::hold);
    PIDs::rightDrive->stop(vex::brakeType::hold);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
}

void fourGoalSolo(bool teamColor){
    vex::timer t;
    colorSorter tongueSorter = autonHelpers::initSorter(&colorSortTongue, 150, 255, 5, 30);
    PIDs::Localizer->setPos({72,24,180});
    PIDs::Localizer->startTracking();
    wing.set(true);
    IntakeManager.intakeSet = intake;
    autonHelpers::pistonDelay(&tongue, 100, true, true, true);
    PIDs::leftDrive->spin(vex::fwd, 4, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 4, vex::volt);
    vex::task::sleep(200);
    driveToPoint({111.5, 26}, 25, 100, 100, 1000, false, true);
    turnToAngle(270, 25, 80, 800, false, false, false);
    driveToPoint({111.5, 6}, 25, 40, 100, 700, false, false);
    PIDs::leftDrive->spin(vex::fwd, 2, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 2, vex::volt);
    autonHelpers::loadFromMatchloader(&frontDistance, 7.0f, &tongueSorter, teamColor, 600, 0);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({112.5, 46}, 10, 60, 100, 1150, false, true);
    tongue.set(false);
    IntakeManager.intakeSet = topScoring;
    PIDs::leftDrive->spin(vex::fwd, -7, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -7, vex::volt);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    vex::task::sleep(800);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({115.5,33}, 20, 100, 0, 1500, false, true);
    IntakeManager.intakeSet = intake;
    turnToPoint({87.5, 56}, 10, 90, 850, true, false, false);
    autonHelpers::pistonDelay(&tongue, 100, true, false, true);
    driveToPoint({87.5, 56}, 10, 100, 100, 800, false, false);
    turnToPoint({74, 66}, 10, 100, 800, false, false, false);
    tongue.set(false);
    driveToPoint({74, 66}, 10, 100, 100, 800, false, false);
    IntakeManager.intakeSet = outtake;
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    vex::task::sleep(1000);
    driveToPoint({82, 60}, 20, 90, 100, 800, false, true);
    IntakeManager.intakeSet = intake;
    turnToPoint({47, 60}, 10, 80, 800, true, false, false);
    autonHelpers::pistonDelay(&tongue, 52, true, false, true);
    driveToPoint({47, 60}, 15, 100, 100, 10000, false, false);
    turnToPoint({22.5, 43}, 20, 100, 1000, false, false, false);
    driveToPoint({22, 43}, 20, 100, 100, 10000, false, false);
    turnToAngle(270, 10, 90, 900, true, false, false);
    driveToPoint({22, 52}, 15, 100, 100, 900, false, true);
    PIDs::leftDrive->spin(vex::fwd, -4, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -4, vex::volt);
    IntakeManager.intakeSet = topScoring;
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    vex::task::sleep(1000);
    driveToPoint({23, 36.5}, 15, 100, 100, 10000, false, false);
    IntakeManager.intakeSet = intake;
    turnToAngle(270, 10, 90, 800, false, false, false);
    driveToPoint({23, 18}, 10, 50, 100, 1200, false, false);
    PIDs::rightDrive->spin(vex::fwd, 3, vex::volt);
    PIDs::leftDrive->spin(vex::fwd, 3, vex::volt);
    autonHelpers::loadFromMatchloader(&frontDistance, 7.0f, &tongueSorter, teamColor, 600, 0);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({27, 34}, 10, 100, 100, 1500, false, true);
    turnToAngle(225, 10, 100, 1000, false, false, false);
    driveToPoint({56, 63}, 15, 100, 100, 1800, false, true);
    driveToPoint({62, 69}, 10, 50, 100, 600, false, true);
    PIDs::leftDrive->spin(vex::fwd, -2, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -2, vex::volt);
    vex::task::sleep(75);
    IntakeManager.intakeSet = midScoringMedium;
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
}

void counterSolo15(bool teamColor){
    vex::timer t;
    colorSorter tongueSorter = autonHelpers::initSorter(&colorSortTongue, 150, 255, 5, 30);
    PIDs::Localizer->setPos({86.5,23.5,0});
    PIDs::Localizer->startTracking();
    autonHelpers::allocateMem(20);
    IntakeManager.intakeSet = intake;
    wing.set(false);
    tongue.set(true);
    driveToPoint({114, 21.75}, 25, 100, 100, 1000, false, false);
    turnToAngle(270, 25, 80, 800, false, false, false);
    driveToPoint({114, 6}, 25, 40, 100, 500, false, false);
    PIDs::leftDrive->spin(vex::fwd, 2, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 2, vex::volt);
    autonHelpers::loadFromMatchloader(&frontDistance, 7.0f, &tongueSorter, teamColor, 350, 0);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    IntakeManager.intakeSet = intake;
    driveToPoint({112.5, 42}, 10, 55, 100, 1150, false, true);
    tongue.set(false);
    IntakeManager.intakeSet = topScoring;
    wait(750, vex::msec); 
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({112.5,33}, 10, 85, 0, 1500, false, true);
    IntakeManager.intakeSet = intake;
    turnToPoint({86, 46}, 10, 100, 850, false, false, false);
    autonHelpers::pistonDelay(&tongue, 100, true, false, true);
    autonHelpers::pistonDelay(&tongue, 85, true, false, false);
    autonHelpers::pistonDelay(&tongue, 56, true, false, true);
    autonHelpers::pistonDelay(&tongue, 44.5, true, false, false);
    autonHelpers::pistonDelay(&tongue, 30, true, false, true);
    driveToPoint({86, 43.5}, 10, 90, 100, 10000, false, false);
    turnToAngle(188, 10, 90, 800, false, false, false);
    driveToPoint({44, 42.5}, 10, 90, 100, 10000, false, false);
    turnToAngle(150, 10, 80, 800, false, false, false);
    driveToPoint({25, 56.5}, 10, 80, 100, 1200, false, false);
    vex::task::sleep(150);
    turnToAngle(105, 10, 90, 800, false, false, false);
    driveToPoint({30, 40.5}, 10, 90, 100, 1000, false, true);
    turnToAngle(0, 10, 90, 800, false, false, false);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    PIDs::leftDrive->spin(vex::fwd, -6.5, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -12, vex::volt);
    while(PIDs::Localizer->getPos().theta < 180) vex::task::sleep(5);
    while(PIDs::Localizer->getPos().theta > 290) vex::task::sleep(5);
    PIDs::leftDrive->spin(vex::fwd, -5, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -5, vex::volt);
    IntakeManager.intakeSet = topScoring;
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    vex::task::sleep(400);
    Point2d newPos = autonHelpers::LidarPoint(rightL, false, frontL, false, true);
    newPos.y=40.5;
    PIDs::Localizer->setPos({newPos.x, newPos.y, PIDs::Localizer->getPos().theta});
    vex::task::sleep(200);
    PIDs::leftDrive->spin(vex::fwd, -10, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -5, vex::volt);
    vex::task::sleep(400);
    driveToPoint({27, 20}, 10, 90, 100, 1500, false, false);
    IntakeManager.intakeSet = intake;
    turnToAngle(270, 10, 100, 600, false, false, false);
    driveToPoint({27, 10}, 10, 45, 100, 550, false, false);
    autonHelpers::loadFromMatchloader(&frontDistance, 7.0f, &tongueSorter, teamColor, 450, 0);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({27, 24}, 40, 90, 100, 1500, false, true);
    turnToAngle(218, 40, 100, 600, false, false, false);
    driveToPoint({56, 58}, 30, 100, 100, 1700, false, true);
    driveToPoint({59.5, 65.5}, 20, 60, 100, 1000, false, true);
    tongue.set(false);
    wing.set(true);
    IntakeManager.intakeSet = midScoringMedium;
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
}

void counterSolo13(bool teamColor){
    vex::timer t;
    colorSorter tongueSorter = autonHelpers::initSorter(&colorSortTongue, 150, 255, 5, 30);
    PIDs::Localizer->setPos({86.5,23.5,0});
    PIDs::Localizer->startTracking();
    autonHelpers::allocateMem(20);
    IntakeManager.intakeSet = intake;
    wing.set(false);
    tongue.set(true);
    driveToPoint({114, 21.75}, 25, 100, 100, 1000, false, false);
    turnToAngle(270, 25, 80, 800, false, false, false);
    driveToPoint({114, 6}, 25, 40, 100, 500, false, false);
    PIDs::leftDrive->spin(vex::fwd, 2, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 2, vex::volt);
    autonHelpers::loadFromMatchloader(&frontDistance, 7.0f, &tongueSorter, teamColor, 350, 0);
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    IntakeManager.intakeSet = intake;
    driveToPoint({112.5, 42}, 10, 55, 100, 1150, false, true);
    tongue.set(false);
    IntakeManager.intakeSet = topScoring;
    wait(750, vex::msec); 
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({112.5,33}, 10, 85, 0, 1500, false, true);
    IntakeManager.intakeSet = intake;
    turnToPoint({86, 46}, 10, 100, 850, false, false, false);
    autonHelpers::pistonDelay(&tongue, 100, true, false, true);
    autonHelpers::pistonDelay(&tongue, 85, true, false, false);
    autonHelpers::pistonDelay(&tongue, 56, true, false, true);
    driveToPoint({86, 43.5}, 10, 90, 100, 10000, false, false);
    turnToAngle(188, 10, 90, 800, false, false, false);
    driveToPoint({44, 42.5}, 10, 90, 100, 10000, false, false);
    turnToAngle(220, 10, 80, 800, false, false, false);
    driveToPoint({14, 24}, 10, 80, 100, 1400, true, false);
    turnToAngle(270, 10, 80, 1000, true, false, false);
    driveToPoint({14, 60}, 10, 85, 100, 900, false, true);
    IntakeManager.intakeSet = topScoring;
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    vex::task::sleep(400);
    Point2d newPos = autonHelpers::LidarPoint(rightL, false, frontL, false, true);
    newPos.y=40.5;
    PIDs::Localizer->setPos({newPos.x, newPos.y, PIDs::Localizer->getPos().theta});
    vex::task::sleep(400);
    IntakeManager.intakeSet = stop;
    driveToPoint({23, 27}, 65, 100, 100, 1200, false, false);
    hood.set(true);
    driveToPoint({23, 18}, 10, 100, 100, 1200, false, false);
    IntakeManager.intakeSet = intake;
    driveToPoint({23, 0}, 10, 40, 100, 1300, false, false);
    autonHelpers::loadFromMatchloader(&frontDistance, 7.0f, &tongueSorter, teamColor, 375, 0);
    IntakeManager.intakeSet = outtake;
    vex::task::sleep(50);
    IntakeManager.intakeSet = intake;
    driveToPoint({27, 24}, 40, 90, 100, 1500, false, true);
    turnToAngle(218, 40, 100, 600, false, false, false);
    driveToPoint({56, 58}, 30, 100, 100, 1700, false, true);
    driveToPoint({60, 65}, 20, 60, 100, 1000, false, true);
    tongue.set(false);
    wing.set(true);
    IntakeManager.intakeSet = midScoringMedium;
    std::cout << "auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    while(t.time(vex::msec) < 15000) vex::task::sleep(5);
    IntakeManager.intakeSet = stop;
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