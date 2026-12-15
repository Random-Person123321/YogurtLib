#include "globals.hpp"

//Just to help tie the different pieces of the library together
//Drivetrain is core library code
//UI & MCL is optional code the user can choose to include
yogurt::UI uiobject;

pros::Controller master (CONTROLLER_MASTER);
pros::MotorGroup r_motors ({-20, 19});
pros::MotorGroup l_motors ({-17, 18});
pros::MotorGroup winch ({-15, 16});
pros::MotorGroup toggles ({-14, 13});

pros::adi::DigitalOut claw ('H');
pros::adi::DigitalOut rake ('G');

yogurt::DriveMotors dm (&l_motors, &r_motors, 2.75);

// Sensors
pros::Imu imu1(1);
pros::Imu imu2(2);
pros::Imu imu3(3);
yogurt::IMU imus({&imu1, &imu2, &imu3});

pros::Rotation vert(4);
pros::Rotation horz(-5);
// WINCH Rotation
pros::Rotation liftEnc(-11);

pros::Distance clawdist(10);

pros::Optical colour(12);

pros::Distance lD(8);
pros::Distance fD(9);
pros::Distance rD(7);
pros::Distance bD(6);

//&vert, 1.957, 0.3848, &horz, 1.99, -4.8545, imus
// vert: +6/10th, horiz: +2in
// yogurt::OdomSensors odometry(&vert, 1.976, 0.625, &horz, 1.971, 1.75, imus, &lD, &fD, &rD, &bD, 0.0, 0.0, 0.0, 0.0);
yogurt::OdomSensors odometry(&vert, 1.976, 0.403, &horz, 1.971, -2.246, imus, &lD, &fD, &rD, &bD, 0.0, 0.0, 0.0, 0.0);
yogurt::ControllerSettings forwards(600.0, 0.0, 25.0, 2.0, 0.75, 1.0, 250);
yogurt::ControllerSettings turning(139.0, 0.0, 12.59, 2.0, 0.75, 8.0, 250); //0.75 tol, 13kd
yogurt::ControllerSettings swings(139.0, 0.0, 12.59, 2.0, 0.75, 8.0, 250);

yogurt::Drivetrain drivetrain(dm, odometry, forwards, turning, swings);
// Add on this line 23.7