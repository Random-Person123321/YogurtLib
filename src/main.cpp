#include "main.h"
#include "yogurtlib/api.hpp"

#include "globals.hpp"
#include "helpers.hpp"
#include "autons.hpp"

uint32_t startTime;
ToggleColour TOGGLE_COLOUR = ToggleColour::RED;
const int liftMax = 325000;

const int liftSpeed = 1500;
yogurt::PID liftPID(60.0, 0.0, 0.0, 10.0);

void classInit() {
    // drivetrain.setHeadingCorrectionGains(25.0, 0.0, 0.0, 3.0);
    drivetrain.setHeadingCorrectionGains(235.0, 0.0, 11.0, 2.0); //x120
    drivetrain.setBoomerangSettleGains({0.5, 2.5, 250}, {0.75, 8.0, 250});
    drivetrain.onCalibrated.push_back([](yogurt::Drivetrain& dt) {uiobject.screen_init(dt); });
    drivetrain.odom.imus.setScale(0, 0.9976645);
    drivetrain.odom.imus.setScale(1, 1.0004675);
    drivetrain.odom.imus.setScale(2, 0.9910535);
    drivetrain.setDistancesOffsets(drivetrain.odom.left, -5.25, -1.75);
    drivetrain.setDistancesOffsets(drivetrain.odom.right, 5.25, -1.75);
    drivetrain.setDistancesOffsets(drivetrain.odom.front, -2.5, 7.75);
    drivetrain.setDistancesOffsets(drivetrain.odom.back, 5.0, -3.0);

    drivetrain.calibrate();
}
/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */

void initialize() { //INIT SHOULD GO HERE!
    pros::Task toggleTask(autoToggle);
    autoClawOn = false;
    pros::Task clawtask(autoClawTask);
    classInit();
    colour.set_led_pwm(0);
    liftEnc.set_data_rate(5);
    claw.set_value(true);
    // liftHome();
    pros::Task liftTask(lift);


}


/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */


void autonomous() {
    yogurt::MotionResult result;
    pros::Task task(debug);
    startTime = pros::millis();
    liftPIDOn = false;
    // leftBlue();
    skills();
    // old();
    // rightBlueTwo();
    // old();
    // result = drivetrain.driveStraight(24.0, 2000);
    // result = drivetrain.boomerang(24, 24, 0.0, 2500, {.lead = 0.6, .curveK = 10000, .closeDist = 5.0}); 
    // endPrint(result);

}
//-0.244
// Horizontal Offset: -5.666
//ertical Offset: -0.263
// Horizontal Offset: -5.668
// Vertical Offset: -0.241
// Horizontal Offset: -5.632
/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol() {
    yogurt::MotionResult result;
    pros::Task task(debug);
    startTime = pros::millis();
    liftPIDOn = false;
    // leftBlue();
    skills();


    /*
    pros::Task task(debug);
    TOGGLE_COLOUR = ToggleColour::RED;
    // liftHome();

    liftPIDOn = true;
    autoClawOn = true;
    autoToggleOn = true;

    // liftPIDTarget = 112984;
    
    
    // bool LastYButtonPressed = false;
    // bool lastBButonPressed = false;
    bool lastR1ButtonPressed = false;
    bool lastR2ButonPressed = false;
    bool LastRButtonPressed = false;
    bool rakeMode = false;

    bool driveIntent = false;
    bool lastClawState = true;

    int cnt = 0;
    while(true) {
        drivetrain.motors.arcade(
            master.get_analog(ANALOG_LEFT_Y),
            master.get_analog(ANALOG_RIGHT_X), true, 1.6);
            
            if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
                liftPIDTarget += liftSpeed;
                // winch.move_voltage(12000);
                // toggles.move_voltage(12000);
            }
            else if(master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
                liftPIDTarget -= liftSpeed;
                // winch.move_voltage(-8000);
                // toggles.move_voltage(-8000);
            }
            else {
                // winch.move_voltage(0);
                // toggles.move_voltage(toggleOn? -8200 : 0);
            }
            
            if (master.get_digital(DIGITAL_B)) {
                liftPIDTarget = liftPercent(15);
            }
            // bool currentBButton = master.get_digital(DIGITAL_B);
            // if (currentBButton && lastBButonPressed != currentBButton) {
            //     clawClose = !clawClose;
            // }
            // lastBButonPressed = currentBButton;

            // CLAW LOGIC
            
            bool currentR1Button = master.get_digital(DIGITAL_R1);
            if (currentR1Button && lastR1ButtonPressed != currentR1Button) {
                autoClawOn = true;
                driveIntent = !driveIntent; //eric y update it so driver doesnt auto open claw
                lastClawState = false;
            }
            lastR1ButtonPressed = currentR1Button;

            bool currentR2Button = master.get_digital(DIGITAL_R2);
            if (currentR2Button && lastR2ButonPressed != currentR2Button) {
                autoClawOn = false; // Turn off the auto claw
                lastClawState = !lastClawState; // Ensure that the next loop doesnt rember a pin that is no longer there
            }
            lastR2ButonPressed = currentR2Button;
            // If using auto Claw and detects in front, clamp
            if (autoClawOn && autoClawDetect && driveIntent) lastClawState = true; // If the auto claw is on and it sees stuff, close it
            claw.set_value(lastClawState);

        if (++cnt % 40 == 0) {
            auto current = winch.get_current_draw_all();
            auto vel = winch.get_actual_velocity_all();
            // std::cout << lastClawState;
            
            // if (print == 0) std::cout << "YES ";
            // else if (print == 1) std::cout << "start ";
            // else if (print == 2)  std::cout << "OPEN User override\n";
            // else if (print == 3) std::cout << "Open\n";
            // std:: cout << liftEnc.get_position() << '\n';
            // std::cout << autoClaw << " " << clawClose << '\n';
            // printf("Vel:%.1lf ", (vel[0] + vel[1]) / 2);
            // printf("mA:%d\n",(current[0] + current[1]) / 2);
        }
    //     // winch.move_voltage(12000);
        pros::delay(5);
    }
    */
}