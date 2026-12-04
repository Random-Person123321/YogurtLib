#pragma once
#include "main.h"
#include "yogurtlib/api.hpp"

extern yogurt::Drivetrain drivetrain;
extern yogurt::UI uiobject;
extern pros::adi::DigitalOut toggle;
extern pros::adi::DigitalOut claw;

extern pros::Controller master;
extern pros::MotorGroup r_motors;
extern pros::MotorGroup l_motors;
extern pros::MotorGroup winch;
extern pros::MotorGroup toggles;

extern pros::adi::DigitalOut claw;

// Sensors
extern pros::Imu imu1;
extern pros::Imu imu2;
extern pros::Imu imu3;


extern pros::Rotation vert;
extern pros::Rotation horz;
// WINCH Rotation
extern pros::Rotation liftEnc;

extern pros::Distance clawdist;

extern pros::Optical colour;

extern bool liftPIDOn;
extern int liftPIDTarget;
extern const int liftMax;
extern const int liftSpeed;

extern bool autoToggleOn;
extern bool autoClawOn;

extern uint32_t startTime;

void lift();

extern void liftHome();