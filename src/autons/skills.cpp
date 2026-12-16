#include "yogurtlib/api.hpp"
#include "autons.hpp"

void matchload(int liftUp, int liftDrop);

void matchload2(int liftUp, int liftDrop);


void skills() {
    yogurt::MotionResult result;
    liftEnc.set_position(0);
    // drivetrain.setPose(yogurt::Pose{9.63, -61.34 -90.0});
    drivetrain.setPose(yogurt::Pose{0.0, -61.0, -90.0});
    TOGGLE_COLOUR = ToggleColour::RED;
    std::cout << "RED\n";
    autoClawOn = false;
    liftPIDOn = false;
    autoToggleOn = true;
    liftPIDTarget = liftPercent(30.0);
    pros::delay(700);
    autoToggleOn = false;
    liftPIDOn = true;
    drivetrain.driveStraight(-14.0, 1000 /*, {.minVolt = 2000.0, .earlyExitRange = 1.0}*/); // -14.0

    // turn and drive into goal
    drivetrain.turnToHeading(180.0, 800/*, {.minVolt = 2000.0, .earlyExitRange = 3.0}*/);
    drivetrain.driveStraight(-18.0, 1000, {.minVolt = 1000.0, .earlyExitRange = 1.0});
    liftPIDTarget = liftPercent(10.0);
    pros::delay(200); // score
    claw.set_value(false);
    claw.set_value(false);
    pros::delay(250);

    // Backing up from goal
    drivetrain.driveStraight(6.5, 500);//6.5
    liftPIDTarget = liftPercent(15.0);//24-25
    drivetrain.turnToHeading(-118.25, 800); // turn for first stack
    autoClawOn = true;
    drivetrain.driveStraight(-23.25, 800); // Drive and auto clamp
    pros::delay(300);
    liftPIDTarget = liftPercent(50.0);
    
    std::cout << "hello?\n";
    // drivetrain.driveToPoint(24.0, -48.0, 1500, 500, {.reversed = true});

    // Turn back into goal
    /*
    Tracking wheel issue, switching to direct movements
    result = drivetrain.turnToPoint(24.0, -44.0, 1200, {.maxVolt = 5000.0, .reversed = true});
    pros::delay(2000);
    endPrint(result);
    result = drivetrain.driveToPoint(24.0, -44.0, 0, 500, {.reversed = true});
    endPrint(result);
    */
    drivetrain.turnToHeading(95.0, 1000, {.maxVolt = 5000.0 });
    drivetrain.driveStraight(-15.0, 1000);
    std::cout << "here?\n";
    drivetrain.driveStraight(-7.0, 750, {}, true);
    //score and constantly drive back ^^
    pros::delay(100);
    liftPIDTarget = liftPercent(15);
    pros::delay(400);
    autoClawOn = false;
    claw.set_value(false);
    pros::delay(250);
    // Drive out goal and turn for second stack
    drivetrain.driveStraight(8.5, 600);
    drivetrain.turnToHeading(153.0, 1000);//152
    autoClawOn = true;
    liftPIDTarget = liftPercent(15);
    drivetrain.driveStraight(-25.8, 1100);
    pros::delay(300);
    // drivetrain.turnToPoint(48.0, -48.0, 1200, {.maxVolt = 5000.0, .reversed = true});
    // drivetrain.driveToPoint(48.0, -48.0, 0, 800, {.reversed = true});
    liftPIDTarget = liftPercent(75);

    // Drive into goal and score
    // drivetrain.driveToPoint(28.0, -48.0, 800, 900, {.maxVolt = 6000.0, .reversed = true});

    drivetrain.turnToHeading(10.0, 1000, {.maxVolt = 5000.0 });
    drivetrain.driveStraight(-15.0, 1000);
    drivetrain.driveStraight(-7.0, 750, {}, true);
    // pros::delay(100);
    liftPIDTarget = liftPercent(45);
    pros::delay(500);
    autoClawOn = false;
    claw.set_value(false);
    // drivetrain.driveStraight(10.0, 500, {.minVolt = 2000, .earlyExitRange = 2.0});
    drivetrain.driveStraight(3.0, 500);
    liftPIDTarget = liftPercent(15.0);
    drivetrain.setDistancesOffsets(drivetrain.odom.right, 9.5, -9.0);
    drivetrain.setDistancesOffsets(drivetrain.odom.front, 5.5, 5.5);

    drivetrain.setDistancesOffsets(drivetrain.odom.left, -9.5, -9.0);
    // Finish stacking second stack and start wall pins?
    drivetrain.distanceReset(drivetrain.odom.right, -70.5, 5);
    drivetrain.distanceReset(drivetrain.odom.front, 70.5, 5);

    drivetrain.driveStraight(4.0, 700);
    drivetrain.turnToHeading(-128.0 + 180, 1000);
    drivetrain.driveStraight(-19.0, 700, {.maxVolt = 9000.0});
    // drivetrain.waitUntil(18.5);
    claw.set_value(true);

    drivetrain.turnToHeading(100.0 + 180, 1200, {.maxVolt = 8000.0, .dir = yogurt::TurnDirection::CLOCKWISE}, true);
    drivetrain.waitUntil(90);
    liftPIDTarget = liftPercent(75);
    pros::delay(800);
    drivetrain.driveStraight(-5.0, 600);
    drivetrain.driveStraight(-7.0, 750, {}, true);
    liftPIDTarget = liftPercent(60);
    // pros::delay(400);
    autoClawOn = false;
    claw.set_value(false);
    drivetrain.driveStraight(-5.0, 600);




    // Mathload #1
    matchload(75, 60);
    liftPIDTarget = liftPercent(15.0);
    // // Mathload #2
    // matchload(100, 75);
    // liftPIDTarget = liftPercent(15.0);

    std::cout << "Reset\n";
    drivetrain.distanceReset(drivetrain.odom.right, -70.5, 5);
    drivetrain.distanceReset(drivetrain.odom.front, 70.5, 5);

    // Drive to matchloader
    drivetrain.driveStraight(5.0, 500);
    std::cout << "drive to pose\n";
    drivetrain.driveToEarlyExit = {2.0, 0.5};
    drivetrain.driveToMinVolt = 1000.0;
    // drivetrain.driveToPose(52.5, -48.0, 90.0, 600, 1000);
    drivetrain.driveToPose(60.0, -48.0, 90.0, 750, 1000);
    autoClawOn = true;
    // drivetrain.driveStraight(-54.5 - drivetrain.getPose().y, 1000);
    // Drive into matchloader and clamp
    drivetrain.driveStraight(-9.0, 850);
    pros::delay(150);
    liftPIDTarget = liftPercent(19.0);

    drivetrain.driveStraight(20.0, 1300);
    liftPIDTarget = liftPercent(30);
    drivetrain.turnToHeading(-70.5, 900);

    drivetrain.driveStraight(-13.5, 900);
    drivetrain.driveStraight(-7.0, 750, {}, true);
    liftPIDTarget = liftPercent(10);
    pros::delay(500);
    autoClawOn = false;
    claw.set_value(false);

    matchload2(45, 30);
    liftPIDTarget = liftPercent(15.0);

    // Get single pin matchload then toggle and center goal
    std::cout << "Reset\n";
    drivetrain.distanceReset(drivetrain.odom.left, 70.5, 5);
    drivetrain.distanceReset(drivetrain.odom.front, -70.5, 5);

    // Drive to matchloader
    drivetrain.driveStraight(5.0, 500);
    std::cout << "drive to pose\n";
    drivetrain.driveToEarlyExit = {2.0, 0.5};
    drivetrain.driveToMinVolt = 1000.0;
    // drivetrain.driveToPose(52.5, -48.0, 90.0, 600, 1000);
    drivetrain.driveToPose(60.0, -48.0, 90.0, 750, 1000);
    autoClawOn = true;
    // drivetrain.driveStraight(-54.5 - drivetrain.getPose().y, 1000);
    // Drive into matchloader and clamp
    drivetrain.driveStraight(-23.0, 850);
    liftPIDTarget = liftPercent(19.0);

    drivetrain.driveStraight(60.0, 1500);
    drivetrain.turnToHeading(0.0, 700);
    autoToggleOn = true;
    drivetrain.driveStraight(7.0, 700);
    autoToggleOn = false;
    //Drive to center goal
    liftPIDTarget = liftPercent(65.0);
    drivetrain.driveStraight(-60.0, 1500);
    drivetrain.driveStraight(-7.0, 750, {}, true);
    liftPIDTarget = liftPercent(50);
    pros::delay(500);
    autoClawOn = false;
    claw.set_value(false);
    liftPIDTarget = liftPercent(50.0);
}

inline void matchload(int liftUp, int liftDrop) {
    std::cout << "Reset\n";
    drivetrain.distanceReset(drivetrain.odom.left, 70.5, 5);
    drivetrain.distanceReset(drivetrain.odom.front, -70.5, 5);

    // Drive to matchloader
    drivetrain.driveStraight(5.0, 500);
    std::cout << "drive to pose\n";
    drivetrain.driveToEarlyExit = {2.0, 0.5};
    drivetrain.driveToMinVolt = 1000.0;
    // drivetrain.driveToPose(52.5, -48.0, 90.0, 600, 1000);
    drivetrain.driveToPose(60.0, -48.0, 90.0, 750, 1000);
    autoClawOn = true;
    // drivetrain.driveStraight(-54.5 - drivetrain.getPose().y, 1000);
    // Drive into matchloader and clamp
    drivetrain.driveStraight(-9.0, 850);
    liftPIDTarget = liftPercent(19.0);

    drivetrain.driveStraight(14.0, 650); // 12.0 worked?
    liftPIDTarget = liftPercent(liftUp);
    drivetrain.turnToHeading(0.0, 600);
    drivetrain.driveStraight(-28.0, 1500);
    drivetrain.driveStraight(-7.0, 750, {}, true);
    liftPIDTarget = liftPercent(liftDrop);
    pros::delay(500);
    autoClawOn = false;
    claw.set_value(false);
}

inline void matchload2(int liftUp, int liftDrop) {
    std::cout << "Reset\n";
    drivetrain.distanceReset(drivetrain.odom.left, 70.5, 5);
    drivetrain.distanceReset(drivetrain.odom.front, -70.5, 5);

    // Drive to matchloader
    drivetrain.driveStraight(5.0, 500);
    std::cout << "drive to pose\n";
    drivetrain.driveToEarlyExit = {2.0, 0.5};
    drivetrain.driveToMinVolt = 1000.0;
    // drivetrain.driveToPose(52.5, -48.0, 90.0, 600, 1000);
    drivetrain.driveToPose(60.0, -48.0, 90.0, 750, 1000);
    autoClawOn = true;
    // drivetrain.driveStraight(-54.5 - drivetrain.getPose().y, 1000);
    // Drive into matchloader and clamp
    drivetrain.driveStraight(-23.0, 850);
    liftPIDTarget = liftPercent(19.0);

    drivetrain.driveStraight(20.0, 1300);
    liftPIDTarget = liftPercent(liftUp);
    drivetrain.turnToHeading(-74.0, 600);

    drivetrain.driveStraight(-13.0, 900);
    drivetrain.driveStraight(-7.0, 750, {}, true);
    liftPIDTarget = liftPercent(liftDrop);
    pros::delay(500);
    autoClawOn = false;
    claw.set_value(false);
}