#include "helpers.hpp"
#include "globals.hpp"
#include "yogurtlib/api.hpp"

bool toggleOn = false;
bool autoToggleOn = false;
bool liftPIDOn = false;
int liftPIDTarget = 0;

bool autoClawDetect = false;
bool autoClawOn = false;
bool vibratefunc = true;

void lift() {
    liftPID.reset();
     // yogurt::PID liftPID(1.6, 0.0, 0.01, 2.0);
    double prevLift = 0.0;
    int cnt = 0;
    bool settled = false;
    while (true) {
        if (!liftPIDOn) {pros::delay(20); continue; }
        int currentEnc = liftEnc.get_position();
        liftPIDTarget = std::clamp(liftPIDTarget, 0, liftMax);
        int setPoint = std::clamp(liftPIDTarget, currentEnc - 20000, currentEnc + 20000);
        double liftErr = (setPoint - currentEnc) / 100.0;
        double a = std::fabs(liftErr);
        if (!settled && a < 5.0) settled = true; //5 degrees of tolerance
        if (settled && a > 10.0) settled = false;
        if (settled) {liftErr = 0.0; prevLift = 0.0; } // Tolerance
        
        double liftOut = liftPID.calculateError(liftErr, 0.02);
        double kS = liftErr > 0 ? 3250.0 : 0.0; // 2500 : 1500
        if(liftErr != 0) liftOut += std::copysign(kS, liftErr);
        if (liftErr < 0) liftOut *= 0.6; //0.66667
        liftOut = std::clamp(liftOut, -12000.0, 12000.0);
        liftOut = yogurt::Drivetrain::slew(liftOut, prevLift, 1500.0);
        prevLift = liftOut;
        
        cnt++;
        if (cnt == 10) {
            cnt = 0;
            // printf("Tar: %d, Enc: %d, Err: %d, Out: %.1lf\n", liftPIDTarget, currentEnc, liftErr, liftOut);
            // printf("Tar: %d\n", currentEnc);
            // auto current = winch.get_current_draw_all();
            // auto vel = winch.get_actual_velocity_all();
            // printf("Vel:%.1lf ", (vel[0] + vel[1]) / 2);
            // printf("mA:%d\n",(current[0] + current[1]) / 2);
            fflush(stdout);
        }
        // std::cout << liftErr << " " << liftOut << '\n'
        // printf("%d,%d,%.1f,%.1f\n", liftPIDTarget, currentEnc, liftErr, liftOut);
        winch.move_voltage(liftOut);
        if (!toggleOn) toggles.move_voltage(liftOut);
        pros::delay(20);
    }
}

void liftHome() {
    winch.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
    toggles.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
    int time = 0;
    int cnt = 0;
    winch.move_voltage(12000);
    toggles.move_voltage(12000);
    while (time < 2500) {
        auto current = winch.get_current_draw_all();
        auto vel = winch.get_actual_velocity_all();
        if ((current[0] + current[1]) / 2 > 2200 &&
        (vel[0] + vel[1]) / 2 < 20){
            liftEnc.set_position(liftMax);
            printf("Homing Done\n");
            return;
        }
        cnt++;
        if (cnt == 20) {
            printf("%d\n", (current[0] + current[1]) / 2);
            printf("%.1lf\n", (vel[0] + vel[1]) / 2);
            cnt = 0;
        }
        pros::delay(10);
        time += 10;
    }
    printf("Homing TIMEOUT\n");
}

void raiseLift() {
    winch.move_voltage(12000);
    toggles.move_voltage(12000);
    pros::delay(400);
    winch.move_voltage(0);
    toggles.move_voltage(0);
}


void autoClawTask() {
    while(true) {
        if (!autoClawOn) {pros::delay(20); continue; }
        double dist = clawdist.get_distance();
        if (dist <= 90.0 && dist >= 55/*&& !master.get_digital(DIGITAL_R2)*/) {
            autoClawDetect = true;
            if (pros::competition::is_autonomous()) claw.set_value(true);
            if (vibratefunc) { 
                master.rumble( ".-");
                vibratefunc = false;
            }
        }
        else {
            autoClawDetect = false;
            vibratefunc = true; 
        }
        // if (pros::competition::is_autonomous()) {
        //     if (autoClawDetect) claw.set_value(true);
        // }
        pros::delay(20);
    }
}


void autoToggle() {
    double reading = colour.get_hue();
    while(true) {
        if (!autoToggleOn) {toggleOn = 0; pros::delay(20); continue; }
        if(master.get_digital(DIGITAL_Y) || pros::competition::is_autonomous()) {
            colour.set_led_pwm(50);
            reading = colour.get_hue();
            if (TOGGLE_COLOUR == ToggleColour::BLUE){
                double target = (180 + 240) / 2;
                if (std::fabs(yogurt::angleDiffDeg(target, reading)) > 30) {
                    toggles.move_voltage(-7000); // -7800
                    toggleOn = 1;
                }
                else { /*pros::delay(150);*/ toggles.move_voltage(0); toggleOn = 0; }
            }
            else {
                if (std::fabs(yogurt::angleDiffDeg(7.0, reading)) >  10) {
                    toggles.move_voltage(-7000); // -7800
                    toggleOn = 1;
                }
                else {/*pros::delay(150);*/ toggles.move_voltage(0); toggleOn = 0; }
            }
        } 
        else {
            colour.set_led_pwm(0);
            toggleOn = 0;
        }
        pros::delay(20);
    }
}

void debug() { // Debug taks
    while (true) {
        yogurt::Pose p = drivetrain.getPose();
        // printf("(X: %.1lf, Y: %.1lf, H: %.1lf, MU1: %.1lf, MU2: %.1lf, MU3: %.1lf)\n", p.x, p.y, p.theta, drivetrain.odom.imus.sensors[0]->get_heading(), drivetrain.odom.imus.sensors[1]->get_heading(), drivetrain.odom.imus.sensors[2]->get_heading());
        printf("(X:%.1lf,Y:%.1lf,H:%.1lf,T:%d)", p.x, p.y, p.theta, pros::millis() - startTime);

        std::vector<double> raw = winch.get_position_all();
        double avg = 0.0;
        for (int i = 0; i < raw.size(); i++){
            avg += raw[i];
        }
        avg = avg / raw.size();
        printf("Enc:%.1lf\n", avg);

        pros::delay(200);
    }
}