#include "yogurtlib/api.hpp"
#include "autons.hpp"

void rightRed() {
    drivetrain.setPose(yogurt::Pose{62.0, 0.0, 0.0});
    TOGGLE_COLOUR = ToggleColour::RED;
    std::cout << "RED\n";
    autoClawOn = false;
    liftPIDOn = false;
    autoToggleOn = true;
    liftPIDTarget = liftPercent(24.0);
    pros::delay(1200);
    autoToggleOn = false;
    liftPIDOn = true;
    drivetrain.driveStraight(-14.0, 1000 /*, {.minVolt = 2000.0, .earlyExitRange = 1.0}*/);

    drivetrain.turnToHeading(90.0, 800/*, {.minVolt = 2000.0, .earlyExitRange = 3.0}*/);
    drivetrain.driveStraight(-18.0, 1000, {.minVolt = 1000.0, .earlyExitRange = 1.0});
    drivetrain.turnToHeading(70.0, 500, {.minVolt = 2000, .earlyExitRange = 5.0});
    drivetrain.driveStraight(-4.0, 500, {.maxVolt = 5000.0}, true);
    claw.set_value(true);
    drivetrain.driveStraight(9.8, 1000, {.headingOffset = 23.0 - drivetrain.getPose().theta});
    liftPIDTarget = liftPercent(6.7);
    autoClawOn = true;
    drivetrain.driveToPoint(30.75, -15.50, 600, 2000, {.maxVolt = 6600.0, .reversed = true}); //y:-17.5
    pros::delay(200);
    claw.set_value(false);
    autoClawOn = false;
    liftPIDTarget = liftPercent(42.0);
    drivetrain.turnToHeading(180.0, 1000, {.maxVolt = 4000.0});
    drivetrain.driveStraight(-21.5, 1000);
    claw.set_value(true);
    pros::delay(500);

    
    drivetrain.driveStraight(15.0, 700, {.minVolt = 3000, .earlyExitRange = 3.0});
    liftPIDTarget = liftPercent(6.7);
    drivetrain.turnToPoint(48.0, -36.9, 800, {.reversed = true });
    // // drivetrain.turnToHeading(100.0, 800.0);
    // // drivetrain.driveToPoint(48.0, -48.0, 400, 1000.0, {.reversed = true});
    autoClawOn = true;
    drivetrain.driveStraight(-22.5, 1000);
    pros::delay(200);
    claw.set_value(false);
    autoClawOn = false;
    pros::delay(200);
    liftPIDTarget = liftPercent(68);
    drivetrain.turnToHeading(-105.0, 1000.0, {.maxVolt = 4000.0});
    drivetrain.driveStraight(-15.50, 800, {.maxVolt = 8500.0});
    drivetrain.driveStraight(-5.0, 500, {.maxVolt = 4000.0});
    liftPIDTarget = liftPercent(50);
    claw.set_value(true);
    pros::delay(500);
    drivetrain.driveStraight(5.0, 1000);
}

void rightRedOne() {
    drivetrain.setPose(yogurt::Pose{62.0, 0.0, 0.0});
    TOGGLE_COLOUR = ToggleColour::RED;
    std::cout << "RED\n";
    autoClawOn = false;
    liftPIDOn = false;
    autoToggleOn = true;
    liftPIDTarget = liftPercent(30.0);
    pros::delay(1500);
    autoToggleOn = false;
    liftPIDOn = true;
    drivetrain.driveStraight(-13.0, 1000 /*, {.minVolt = 2000.0, .earlyExitRange = 1.0}*/);

    drivetrain.turnToHeading(90.0, 800/*, {.minVolt = 2000.0, .earlyExitRange = 3.0}*/);
    drivetrain.driveStraight(-18.0, 1000, {.minVolt = 1000.0, .earlyExitRange = 1.0});
    // drivetrain.turnToHeading(70.0, 500, {.minVolt = 2000, .earlyExitRange = 5.0});
    drivetrain.driveStraight(-4.0, 500, {.maxVolt = 5000.0}, true);
    claw.set_value(true);
    
    drivetrain.driveStraight(5.0, 1000);
}

void old() { // Actually right red three pin
    yogurt::MotionResult result;
    liftEnc.set_position(0);
    // drivetrain.setPose(yogurt::Pose{9.63, -61.34 -90.0});
    drivetrain.setPose(yogurt::Pose{0.0, -62.0, -90.0});
    TOGGLE_COLOUR = ToggleColour::RED;
    std::cout << "Left Blue\n";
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
    liftPIDTarget = liftPercent(15.0);//24-25
    drivetrain.turnToHeading(-118.75, 800); // turn for first stack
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
    drivetrain.turnToHeading(152.0, 1000);//152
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
    drivetrain.driveStraight(5.0, 500);
}