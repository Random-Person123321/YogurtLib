#include "yogurtlib/api.hpp"
#include "autons.hpp"

void matchload(int liftUp, int liftDrop);

void matchload2(int liftUp, int liftDrop, double dist = -10.0, int resetTimes = 2);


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
    // pros::delay(700);
    drivetrain.driveStraight(7.0, 700);
    autoToggleOn = false;
    liftPIDOn = true;
    drivetrain.driveStraight(-14.0, 800 /*, {.minVolt = 2000.0, .earlyExitRange = 1.0}*/); // -14.0

    // turn and drive into goal
    drivetrain.turnToHeading(180.0, 800/*, {.minVolt = 2000.0, .earlyExitRange = 3.0}*/);
    drivetrain.driveStraight(-18.0, 1000, {.minVolt = 1000.0, .earlyExitRange = 1.0});
    liftPIDTarget = liftPercent(10.0);
    pros::delay(200); // score
    claw.set_value(false);
    claw.set_value(false);
    pros::delay(250);

    // Backing up from goal
    drivetrain.driveStraight(6.0, 500);//6.5
    liftPIDTarget = liftPercent(15.0);//24-25
    drivetrain.turnToHeading(-117.5, 750); // turn for first stack, -117.5
    autoClawOn = true;
    drivetrain.driveStraight(-23.25, 800); // Drive and auto clamp
    pros::delay(150);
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
    drivetrain.turnToHeading(100.0, 1000, {.maxVolt = 5000.0 }); // 95
    drivetrain.driveStraight(-15.0, 1000, {.minVolt = 800.0, .earlyExitRange = 1.0});
    std::cout << "here?\n";
    drivetrain.driveStraight(-7.0, 750, {}, true);
    //score and constantly drive back ^^
    liftPIDTarget = liftPercent(15);
    pros::delay(400);
    autoClawOn = false;
    claw.set_value(false);
    // pros::delay(250);
    // Drive out goal and turn for second stack
    drivetrain.driveStraight(8.5, 600);
    drivetrain.turnToHeading(151.25, 850);//152, 151.75
    autoClawOn = true;
    liftPIDTarget = liftPercent(15);
    drivetrain.driveStraight(-25.8, 1100);
    pros::delay(300);
    // drivetrain.turnToPoint(48.0, -48.0, 1200, {.maxVolt = 5000.0, .reversed = true});
    // drivetrain.driveToPoint(48.0, -48.0, 0, 800, {.reversed = true});
    liftPIDTarget = liftPercent(65);

    // Drive into goal and score
    // drivetrain.driveToPoint(28.0, -48.0, 800, 900, {.maxVolt = 6000.0, .reversed = true});

    drivetrain.turnToHeading(8.0, 1000, {.maxVolt = 5000.0 }); //10
    drivetrain.driveStraight(-15.0, 1000, {.minVolt = 800.0, .earlyExitRange = 1.0});
    drivetrain.driveStraight(-7.0, 750, {}, true);
    // pros::delay(100);
    liftPIDTarget = liftPercent(45);
    pros::delay(300);
    autoClawOn = false;
    claw.set_value(false);
    // drivetrain.driveStraight(10.0, 500, {.minVolt = 2000, .earlyExitRange = 2.0});
    // drivetrain.driveStraight(3.0, 500);
    liftPIDTarget = liftPercent(15.0);

    // Mathload #1
    matchload(75, 60);
    drivetrain.driveStraight(5.0, 500, {.minVolt = 1500.0, .earlyExitRange = 1.0});
    liftPIDTarget = liftPercent(15.0);
    // // Mathload #2
    // matchload(100, 75);
    // liftPIDTarget = liftPercent(15.0);

    // Drive to matchloader
    std::cout << "drive to pose\n";
    drivetrain.driveToEarlyExit = {2.0, 0.5};
    drivetrain.driveToMinVolt = 1000.0;
    // drivetrain.driveToPose(52.5, -48.0, 90.0, 600, 1000);
    drivetrain.driveToPose(61.0, -48.0, 90.0, 750, 1000); // drive extra to be closer to wall

    std::cout << "Reset\n";
    drivetrain.distanceReset(drivetrain.odom.back, -70.5, 3);
    drivetrain.distanceReset(drivetrain.odom.right, 70.5, 3);
    autoClawOn = true;
    // drivetrain.driveStraight(-54.5 - drivetrain.getPose().y, 1000);

    // Drive into matchloader and clamp
    drivetrain.driveStraight(-13.75, 650); // -11.0, -13.0
    claw.set_value(true); // If auto claw did not clamp, explicitly set to close
    pros::delay(600); // Extra time for single pin matchloader to adjust, also no lift up for pin and ease of matchloading

    drivetrain.driveStraight(16.7, 750); // 16.0
    liftPIDTarget = liftPercent(30);
    std::cout << "Is is here?\n";
    drivetrain.turnToHeading(-60.0, 800);

    drivetrain.driveStraight(-13.5, 900, {.minVolt = 800.0, .earlyExitRange = 1.0});
    drivetrain.driveStraight(-7.0, 750, {}, true);
    liftPIDTarget = liftPercent(10);
    pros::delay(300);
    autoClawOn = false;
    claw.set_value(false);
    // drivetrain.distanceReset(drivetrain.odom.left, 70.5, 3); // ????
    drivetrain.setPose(yogurt::Pose{46.5, -30.0, drivetrain.getPose().theta});

    matchload2(45, 30, -15.0, 4); // 13.0
    
    matchload2(60, 45, -15.0); // 13.0

    matchload2(75, 60, -15.0); // -11, -13

    // Get single pin matchload then toggle and center goal
    // drivetrain.distanceReset(drivetrain.odom.left, 70.5, 5); moving reset to be later like everythig else
    // drivetrain.distanceReset(drivetrain.odom.front, -70.5, 5);

    // Drive to matchloader
    drivetrain.driveStraight(5.0, 500, {.minVolt = 2000.0, .earlyExitRange = 1.0});
    liftPIDTarget = liftPercent(15.0);
    std::cout << "drive to pose\n";
    drivetrain.driveToEarlyExit = {2.0, 0.5};
    drivetrain.driveToMinVolt = 1000.0;
    // drivetrain.driveToPose(52.5, -48.0, 90.0, 600, 1000);
    drivetrain.driveToPose(61.5, -48.0, 90.0, 750, 1000); // 60, -48

    // Reset
    std::cout << "Reset\n";
    drivetrain.distanceReset(drivetrain.odom.right, 70.5, 1);
    drivetrain.distanceReset(drivetrain.odom.back, -70.5, 1);
    autoClawOn = true;
    // drivetrain.driveStraight(-54.5 - drivetrain.getPose().y, 1000);
    // Drive into matchloader and clamp
    drivetrain.driveStraight(-15.0, 850); //-12.5
    claw.set_value(true);
    pros::delay(600);

    drivetrain.driveStraight(48.0, 1500, {.minVolt = 1000.0, .headingOffset = yogurt::angleDiffDeg(90.0, drivetrain.getPose().theta), .earlyExitRange = 1.5}); // 60, THIS IS RIGHT 87.5
    drivetrain.turnToHeading(0.0, 1000, {.minVolt = 1000.0, .earlyExitRange = 5.0});
    autoToggleOn = true;
    drivetrain.driveStraight(10.0, 850, {.slewRate = 1200.0});
    autoToggleOn = false;
    //Drive to center goal
    liftPIDTarget = liftPercent(35.0);
    drivetrain.driveStraight(-50.0, 1300, {.minVolt = 5000.0, .earlyExitRange = 5.0});
    drivetrain.driveStraight(-14, 600, {.minVolt = 1000.0, .headingOffset = yogurt::angleDiffDeg(-60.0, drivetrain.getPose().theta)});

    liftPIDTarget = liftPercent(25);
    drivetrain.driveStraight(-7.0, 750, {}, true);
    pros::delay(500);
    autoClawOn = false;
    claw.set_value(false);
    // liftPIDTarget = liftPercent(50.0);
    drivetrain.driveStraight(2.0, 200);
}

inline void matchload(int liftUp, int liftDrop) {
    std::cout << "Reset\n";
    drivetrain.distanceReset(drivetrain.odom.right, -70.5, 3);
    drivetrain.distanceReset(drivetrain.odom.front, 70.5, 3);

    // Drive to matchloader
    // drivetrain.driveStraight(5.0, 500, {.minVolt = 2000.0, .earlyExitRange = 1.0});
    std::cout << "drive to pose\n";
    drivetrain.driveToEarlyExit = {2.0, 0.5};
    drivetrain.driveToMinVolt = 1000.0;
    // drivetrain.driveToPose(52.5, -48.0, 90.0, 600, 1000);
    drivetrain.driveToPose(60.0, -48.0, 90.0, 750, 1000);
    autoClawOn = true;
    // drivetrain.driveStraight(-54.5 - drivetrain.getPose().y, 1000);

    // Drive into matchloader and clamp
    drivetrain.driveStraight(-14.5, 850); // 9
    liftPIDTarget = liftPercent(19.0);

    drivetrain.driveStraight(14.0, 650); // 12.0 worked?
    liftPIDTarget = liftPercent(liftUp);
    drivetrain.turnToHeading(0.0, 600);
    drivetrain.driveStraight(-28.0, 1500, {.minVolt = 800.0, .earlyExitRange = 1.0});
    drivetrain.driveStraight(-7.0, 750, {}, true);
    liftPIDTarget = liftPercent(liftDrop);
    pros::delay(300);
    autoClawOn = false;
    claw.set_value(false);
}

inline void matchload2(int liftUp, int liftDrop, double dist, int resetTimes) {
    std::cout << "Reset\n";

    // Drive to matchloader
    drivetrain.driveStraight(5.0, 500, {.minVolt = 2000.0, .earlyExitRange = 1.0});
    liftPIDTarget = liftPercent(15.0);
    std::cout << "drive to pose\n";
    drivetrain.driveToEarlyExit = {2.0, 0.5};
    drivetrain.driveToMinVolt = 1000.0;
    // drivetrain.driveToPose(52.5, -48.0, 90.0, 600, 1000);
    drivetrain.driveToPose(60.0, -48.0, 90.0, 750, 1000);
    drivetrain.distanceReset(drivetrain.odom.right, 70.5, resetTimes);
    drivetrain.distanceReset(drivetrain.odom.back, -70.5, resetTimes);
    autoClawOn = true;
    // drivetrain.driveStraight(-54.5 - drivetrain.getPose().y, 1000);
    // Drive into matchloader and clamp
    drivetrain.driveStraight(dist, 650);
    pros::delay(200); // Removed timeout is now here for consistent clamp
    liftPIDTarget = liftPercent(19.0);

    drivetrain.driveStraight(16.7, 700); // 16
    liftPIDTarget = liftPercent(liftUp);
    drivetrain.turnToHeading(-60.0, 800);

    drivetrain.driveStraight(-14.0, 800, {.minVolt = 1000.0, .earlyExitRange = 0.5});
    drivetrain.driveStraight(-7.0, 750, {.maxVolt = 7500.0}, true);
    liftPIDTarget = liftPercent(liftDrop);
    pros::delay(300);
    autoClawOn = false;
    claw.set_value(false);
}