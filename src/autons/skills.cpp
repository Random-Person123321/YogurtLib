#include "yogurtlib/api.hpp"
#include "autons.hpp"

void skills() {
    liftEnc.set_position(0);
    // drivetrain.setPose(yogurt::Pose{9.63, -61.34 -90.0});
    drivetrain.setPose(yogurt::Pose{0.0, -62.0, -90.0});
    TOGGLE_COLOUR = ToggleColour::RED;
    std::cout << "RED\n";
    autoClawOn = false;
    liftPIDOn = false;
    autoToggleOn = true;
    liftPIDTarget = liftPercent(30.0);
    pros::delay(700);
    autoToggleOn = false;
    liftPIDOn = true;
    drivetrain.driveStraight(-14.0, 1000 /*, {.minVolt = 2000.0, .earlyExitRange = 1.0}*/);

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
    liftPIDTarget = liftPercent(10.0);//24-25
    drivetrain.turnToHeading(-118.75, 800); // turn for first stack
    autoClawOn = true;
    drivetrain.driveStraight(-23.25, 800); // Drive and auto clamp
    pros::delay(300);
    liftPIDTarget = liftPercent(50.0);
    
    std::cout << "hello?\n";
    // drivetrain.driveToPoint(24.0, -48.0, 1500, 500, {.reversed = true});
    // Turn back into goal
    drivetrain.turnToPoint(24.0, -44.0, 1200, {.maxVolt = 5000.0, .reversed = true});
    drivetrain.driveToPoint(24.0, -44.0, 0, 500, {.reversed = true});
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
    drivetrain.driveStraight(8.25, 600);
    drivetrain.turnToHeading(150.0, 1000);//152
    autoClawOn = true;
    liftPIDTarget = liftPercent(10);
    drivetrain.driveStraight(-25.8, 1100);
    pros::delay(300);
    // drivetrain.turnToPoint(48.0, -48.0, 1200, {.maxVolt = 5000.0, .reversed = true});
    // drivetrain.driveToPoint(48.0, -48.0, 0, 800, {.reversed = true});
    liftPIDTarget = liftPercent(75);

    // Drive into goal and score
    drivetrain.driveToPoint(28.0, -48.0, 800, 900, {.maxVolt = 6000.0, .reversed = true});
    drivetrain.driveStraight(-7.0, 750, {}, true);
    pros::delay(100);
    liftPIDTarget = liftPercent(50);
    pros::delay(400);
    autoClawOn = false;
    claw.set_value(false);
    // drivetrain.driveStraight(10.0, 500, {.minVolt = 2000, .earlyExitRange = 2.0});
    liftPIDTarget = liftPercent(10.0);


    // Drive to matchloader
    //59.0x matchload
    std::cout << "drive to pose\n";
    drivetrain.driveToEarlyExit = {2.0, 0.5};
    drivetrain.driveToMinVolt = 1000.0;
    drivetrain.driveToPose(52.5, -48.0, 90.0, 600, 1000);
    autoClawOn = true;
    // drivetrain.driveStraight(-54.5 - drivetrain.getPose().y, 1000);
    drivetrain.driveStraight(-6.5, 650);
}