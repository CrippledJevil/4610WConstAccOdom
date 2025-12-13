#include "autons/autons.h"
using namespace PIDs;

void tongueDelay(){
    while(PIDs::Localizer->getPose().y < 35){
        vex::this_thread::sleep_for(5);
    }
    tongue.set(true);
}
void tongueDelaySolo(){
    while(PIDs::Localizer->getPose().x > 78){
        vex::this_thread::sleep_for(5);
    }
    IntakeManager.intakeSet = intakeValues::intake;
    tongue.set(true);
}

void loadFromMatchloader(vex::distance* distSensor, float idleDist, colorSorter* sorter, bool color, int timeout, int postWait) {
    int count = 0;
    bool colorBad = false;
    vex::timer t = vex::timer();
    while(count < 3 && t.time(vex::msec) < timeout) {
        colorBad = (color && sorter->isBlue()) || (!color && sorter->isRed());
        if(colorBad||t.time(vex::msec) > timeout) break;
        while(distSensor->objectDistance(vex::inches) > idleDist && t.time(vex::msec) < timeout) {
            std::cout << colorSortTongue.hue() << " " ;
            std::cout << sorter->isRed() << std::endl;
            colorBad = (color && sorter->isBlue()) || (!color && sorter->isRed());
            if(colorBad) break;
            // std::cout << "Distance: " << distSensor->objectDistance(vex::inches) << " colorbad: " << colorBad << std::endl;
            vex::this_thread::sleep_for(5);
        }
        if(colorBad) break;
        count++;
        std::cout << "Count: " << count << std::endl;
        while(distSensor->objectDistance(vex::inches) < idleDist && t.time(vex::msec) < timeout) {
            std::cout << colorSortTongue.hue() << " " ;
            std::cout << sorter->isRed() << std::endl;
            colorBad = (color && sorter->isBlue()) || (!color && sorter->isRed());
            if(colorBad) break;
            // std::cout << "Distance: " << distSensor->objectDistance(vex::inches) << " colorbad: " << colorBad << std::endl;
            vex::this_thread::sleep_for(5);
        }
        if(colorBad) break;
    }
    IntakeManager.intakeSet = intakeValues::colorSort;
    vex::wait(postWait, vex::msec);
}

void LeftSide72(bool teamColor) {
    IntakeManager.intakeSet = intakeValues::intake;
    driveToPoint({48, 48}, 10, 100, 100, 5000, false, false, false);
}

void RightSide72(bool teamColor) {
    vex::timer t;
    colorSortTongue.setLight(vex::ledState::on);
    colorSortTongue.setLightPower(100);
    colorSorter sorter = colorSorter(&colorSortTongue, 150, 255, 5, 30);
    sorter.startDetecting();
    vex::thread a = vex::thread(tongueDelay);
    colorSortFlap.set(true);
    lift.set(true);
    PIDs::Localizer->setPos({90.5,22.25,80});
    PIDs::Localizer->startTracking();
    IntakeManager.intakeSet = intakeValues::intakebottom;
    driveToPoint({96, 46}, 10, 85, 100, 1000, true, false, false);
    driveToPoint({97, 48.5}, 10, 40, 100, 200, true, true, false);
    turnToAngle(135, 5, 75, 1000, true, false);
    tongue.set(false);
    driveToPoint({74.5, 45.5}, 10, 85, 0, 700, true, false, false);
    IntakeManager.intakeSet = intakeValues::outtakebottom;
    vex::this_thread::sleep_for(1100);
    IntakeManager.intakeSet = intakeValues::intake;
    driveToPoint({123, 28}, 10, 100, 100, 1200, true, true, false);
    tongue.set(true);
    driveToPoint({123, 28}, 10, 90, 100, 900, true, true, false);
    turnToAngle(270, 10, 75, 950, true, false);
    driveToPoint({123, 6}, 10, 40, 0, 1000, true, false, false);
    PIDs::leftDrive->spin(vex::fwd, 3, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 3, vex::volt);
    loadFromMatchloader(&frontDistance, 7.0f, &sorter, teamColor, 1500, 0);
    // colorSortFlap.set(false);
    // vex::task::sleep(400);
    PIDs::leftDrive->stop();
    PIDs::rightDrive->stop();
    IntakeManager.intakeSet = intakeValues::outtake;
    vex::this_thread::sleep_for(350);
    IntakeManager.intakeSet = intakeValues::intakebottom;
    hood.set(true);
    driveToPoint({123, 52}, 10, 90, 20, 1000, true, true, false);
    turnToAngle(270, 10, 75, 600, true, false);
    tongue.set(false);
    IntakeManager.intakeSet = intakeValues::topScoring;
    PIDs::leftDrive->spin(vex::fwd, -3, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -3, vex::volt);
    vex::task::sleep(1200);
    std::cout << "Auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({121, 42}, 10, 90, 100, 700, false, false, false);
    turnToAngle(utils::angleBetweenPoints(PIDs::Localizer->getPose(), {113, 40}), 5, 100, 500, true, false);
    driveToPoint({113, 40}, 10, 90, 100, 500, true, false, false);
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
    colorSortTongue.setLight(vex::ledState::on);
    colorSortTongue.setLightPower(100);
    colorSorter sorter = colorSorter(&colorSortTongue, 150, 255, 5, 30);
    sorter.startDetecting();
    vex::thread a = vex::thread(tongueDelay);
    colorSortFlap.set(true);
    lift.set(true);
    PIDs::Localizer->setPos({90.5,22.25,80});
    PIDs::Localizer->startTracking();
    IntakeManager.intakeSet = intakeValues::intake;
    driveToPoint({96, 46}, 10, 85, 100, 1000, true, false, false);
    driveToPoint({114, 28}, 10, 100, 100, 900, true, true, false);
    driveToPoint({114, 28}, 10, 90, 100, 600, true, true, false);
    turnToAngle(270, 10, 75, 950, true, false);
    PIDs::leftDrive->spin(vex::fwd, 4.5, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 4.5, vex::volt);
    vex::task::sleep(1000);
    PIDs::leftDrive->spin(vex::fwd, 3, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 3, vex::volt);
    loadFromMatchloader(&frontDistance, 7.0f, &sorter, teamColor, 1500, 0);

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
    driveToPoint({120.5, 52}, 10, 90, 20, 900, true, true, false);
    turnToAngle(270, 10, 75, 600, true, false);
    tongue.set(false);
    IntakeManager.intakeSet = intakeValues::topScoring;
    PIDs::leftDrive->spin(vex::fwd, -3, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -3, vex::volt);
    vex::task::sleep(1400);
    driveToPoint({120.5, 40}, 10, 50, 0, 300, false, false, false);
    IntakeManager.intakeSet = intakeValues::intake;
    driveToPoint({120.5, 52}, 10, 50, 0, 1000, true, true, false);
    PIDs::leftDrive->spin(vex::fwd, -8, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -8, vex::volt);
    std::cout << "Auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    // Autonomous code for Right Side 72-point routine
}

void Solo339(bool teamColor) {
    vex::timer t;
    colorSortTongue.setLight(vex::ledState::on);
    colorSortTongue.setLightPower(100);
    colorSorter sorter = colorSorter(&colorSortTongue, 150, 255, 5, 30);
    sorter.startDetecting();
    vex::thread a = vex::thread(tongueDelay);
    colorSortFlap.set(true);
    lift.set(true);
    PIDs::Localizer->setPos({90.5,22.25,80});
    PIDs::Localizer->startTracking();
    IntakeManager.intakeSet = intakeValues::intakebottom;
    driveToPoint({96, 46}, 10, 90, 100, 850, true, false, false);
    driveToPoint({97, 48.5}, 10, 50, 100, 200, true, true, false);
    turnToAngle(135, 5, 85, 800, true, false);
    tongue.set(false);
    driveToPoint({74.5, 45.5}, 10, 90, 0, 700, true, false, false);
    IntakeManager.intakeSet = intakeValues::outtakebottom;
    vex::this_thread::sleep_for(950);
    IntakeManager.intakeSet = intakeValues::intake;
    driveToPoint({122, 28}, 10, 100, 100, 1200, true, true, false);
    tongue.set(true);
    driveToPoint({122, 28}, 10, 90, 100, 900, true, true, false);
    turnToAngle(270, 10, 85, 950, true, false);
    driveToPoint({122, 6}, 10, 40, 0, 1000, true, false, false);
    PIDs::leftDrive->spin(vex::fwd, 3, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, 3, vex::volt);
    loadFromMatchloader(&frontDistance, 7.0f, &sorter, teamColor, 900, 0);
    // colorSortFlap.set(false);
    // vex::task::sleep(400);
    PIDs::leftDrive->stop();
    PIDs::rightDrive->stop();
    IntakeManager.intakeSet = intakeValues::outtake;
    vex::this_thread::sleep_for(350);
    IntakeManager.intakeSet = intakeValues::intakebottom;
    hood.set(true);
    driveToPoint({124, 52}, 10, 90, 20, 1000, true, true, false);
    turnToAngle(270, 10, 85, 300, true, false);
    tongue.set(false);
    IntakeManager.intakeSet = intakeValues::topScoring;
    PIDs::leftDrive->spin(vex::fwd, -3, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -3, vex::volt);
    vex::task::sleep(900);
    std::cout << "Auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    driveToPoint({123, 42}, 10, 100, 100, 600, false, false, false);
    turnToAngle(175, 15, 100, 450, false, false);
    vex::thread b = vex::thread(tongueDelaySolo);
    lift.set(false);
    driveToPoint({44, 58}, 10, 90, 100, 1300, true, false, false);
    driveToPoint({48, 48}, 10, 50, 100, 400, true, false, false);
    turnToAngle(225, 5, 100, 800, true, false);
    driveToPoint({72, 72}, 10, 65, 100, 600, true, true, false);
    PIDs::leftDrive->spin(vex::fwd, -5.5, vex::volt);
    PIDs::rightDrive->spin(vex::fwd, -5.5, vex::volt);
    IntakeManager.intakeSet = intakeValues::midScoring;
    std::cout << "Auton Time: " << t.time(vex::msec) << " ms" << std::endl;
    while(t.time(vex::msec) < 15000) {
        vex::this_thread::sleep_for(5);
    }
    IntakeManager.intakeSet = intakeValues::stop;
    // Autonomous code for Right Side 72-point routine
}

void Skills(bool teamColor) {
    // Autonomous code for Skills routine
}

void drivePIDTuning(){
    PIDs::Localizer->setPos({96,12,270});
    PIDs::Localizer->startTracking();
    driveToPoint({96, 24}, 10, 100, 100, 10000, true, true, false);
    std::cout << "Drive PID Test Complete" << std::endl;
}

void turnPIDTuning(){
    turnToAngle(90, 5, 100, 5000, true, false);
}