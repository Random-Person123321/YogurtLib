#pragma once
#include "globals.hpp"

enum ToggleColour {
    BLUE,
    RED
};

extern ToggleColour TOGGLE_COLOUR;

inline void endPrint(yogurt::MotionResult result) {
    std::cout << yogurt::entostr(result) << '\n';
    yogurt::Pose p = drivetrain.getPose();
    std::cout << p.x << ' ';
    std::cout << p.y << ' ';
    std::cout << p.theta << '\n';
}

extern bool liftPIDOn;
extern int liftPIDTarget;
extern const int liftMax;
extern const int liftSpeed;
extern yogurt::PID liftPID;
extern void lift();
extern void liftHome();
inline double liftPercent(double per) {
    return per * liftMax / 100.0;
}

extern bool useAutoClaw;
extern bool autoClawDetect;
extern bool autoClawOn;
extern bool vibratefunc;   //Alan vibrate func
extern void autoClawTask();

extern bool toggleOn;
extern bool autoToggleOn;
extern void autoToggle();

extern void raiseLift();

extern void debug();