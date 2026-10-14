#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "pros/adi.hpp"
#include "pros/distance.hpp"
#include "pros/motors.h"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"
#include <iterator>
#include <cmath>
#include "pros/screen.hpp"
// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);
// motor groups
pros::MotorGroup leftMotors({20, 11}, pros::MotorGearset::blue);
pros::MotorGroup rightMotors({-8, -2}, pros::MotorGearset::blue);
pros::Motor leftGreen(15, pros::MotorGearset::green); 
pros::Motor rightGreen(-6, pros::MotorGearset::green); 

// Inertial Sensor on port 13
pros::Imu imu(13); 
// tracking wheels
// horizontal tracking wheel encoder. Rotation sensor, port 8, not reversed
pros::Rotation horizontalEnc(0);
// vertical tracking wheel encoder. Rotation sensor, port 15, reversed
pros::Rotation verticalEnc(0);
// horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_275, -5.75);
// vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_275, -2.5);
const double PI = 3.14159265358979323846;
int deadband(int value) {
    if (abs(value) < 5) {
        return 0;
    }
    return value;
}
// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors, // left motor group
                              &rightMotors, // right motor group
                              // half motor group
                              10, // 10 inch track width
                              lemlib::Omniwheel::NEW_275, // using new 2.75" omnis
                              360, // drivetrain rpm is 360
                              2 // horizontal drift is 2. If we had traction wheels, it would have been 8 
);
// lateral motion controller
lemlib::ControllerSettings linearController(11.3, // proportional gain (kP)
                                            0, // integral gain (kI)
                                            6, // derivative gain (kD)
                                            .5, // anti windup
                                            1, // small error range, in inches
                                            75, // small error range timeout, in milliseconds
                                            2, // large error range, in inches
                                            150, // large error range timeout, in milliseconds
                                            0 // maximum acceleration (slew)
);
// angular motion controller
lemlib::ControllerSettings angularController(3.7, // proportional gain (kP)
                                             0, // integral gain (kI)
                                             25.5, // derivative gain (kD)
                                             0, // anti windup
                                             1, // small error range, in degrees
                                             50, // small error range timeout, in milliseconds
                                             2, // large error range, in degrees
                                             200, // large error range timeout, in milliseconds
                                             0 // maximum acceleration (slew)
);
// sensors for odometry
lemlib::OdomSensors sensors(
    nullptr,      // vertical tracking wheel
    nullptr,        // no second vertical tracking wheel
    nullptr,        // horizontal tracking wheel
    nullptr,        // no second horizontal tracking wheel
    &imu            // inertial sensor
);
// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttleCurve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
);
// input curve for steer input during driver control
lemlib::ExpoDriveCurve steerCurve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
);
// create the chassis
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);
pros::Motor cascade1(1);
pros::Motor cascade2(-10);
pros::Motor toggles(16); 
pros::adi::DigitalOut clawPiston('A');
const int CASCADE_SPEED = 120;


void initialize() {
    chassis.calibrate();

    pros::Task screenTask([]() {
        while (true) {
            lemlib::Pose pose = chassis.getPose();
            pros::screen::print(pros::E_TEXT_MEDIUM, 1, "X: %.2f     ",pose.x);
            pros::screen::print(pros::E_TEXT_MEDIUM, 2, "Y: %.2f     ", pose.y);
            pros::screen::print(pros::E_TEXT_MEDIUM, 3, "Theta: %.2f     ", pose.theta);
            pros::delay(50);
        }
    });
}
/**
 * Runs while the robot is disabled
 */
void disabled() {}
/**
 * runs after initialize if the robot is connected to field control
 */
void competition_initialize() {}
// get a path used for pure pursuit
// this needs to be put outside a function
ASSET(example_txt); // '.' replaced with "_" to make c++ happy
/**
 * Runs during auto
 *
 * This is an example autonomous routine which demonstrates a lot of the features LemLib has to offer
 */
void exit_condition(lemlib::Pose target, double exitDist) {
    chassis.waitUntil(fabs(chassis.getPose().distance(target)) - exitDist);
    chassis.cancelMotion();
}
void cascade(float speed, int time) {
    cascade1.move_velocity(speed);
    cascade2.move_velocity(speed);
    pros::delay(time);
    cascade1.move_velocity(0);
    cascade2.move_velocity(0);
}
void redLeft() {

    /*chassis.moveToPoint(11.73, 2.22, 1000, {.forwards = false, .earlyExitRange = 2});
    chassis.turnToHeading(85, 1000);
    chassis.moveToPoint(-6, .36, 1000, {.forwards = false, .minSpeed = 80});
    chassis.moveToPoint(3, .36, 1000, {.forwards = true});
    chassis.moveToPoint(-6, .36, 1000, {.forwards = false, .minSpeed = 80});*/
}

void redRight() {

    // sets break mode for claw
    //claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    //chassis.set_velocity(200); 
    chassis.setPose(0, 0, 0);
    chassis.moveToPose(-7.67, 3.73, -66.83, 2000, {.forwards = false, .earlyExitRange = .5}); 
    toggles.move_velocity(-200); 
    /*pros::delay(2000); 
    chassis.moveToPose(5, -3, -65.44, 1500, {.forwards = false, .earlyExitRange = .5, .lead = 0.3}); 
    //pros::delay(2000); 
    chassis.moveToPose(-6.20, 2.41, -62.57,  2000, {.forwards = false, .earlyExitRange = .5, .lead = 0.3}); 
    //pros::delay(2000); 
    chassis.moveToPose(3.83, -1.93, -65.44, 2000, {.forwards = false, .earlyExitRange = .5, .lead = 0.3});*/
    

   /* clawPiston.set_value(true);
    pros::delay(2000); 
    cascade(-CASCADE_SPEED, 700); */
    //cascade()
    /*chassis.moveToPose(0, 0, 0, 1000, {.forwards = false, .earlyExitRange = .5}); 
    pros::delay(2000); 
    chassis.moveToPose(-6.7, 8.17, -58.56, 1000, {.forwards = false, .earlyExitRange = .5});
    pros::delay(2000); 
    chassis.moveToPose(3.35, -0.95, -61.48, 1000, {.forwards = false, .earlyExitRange = .5});
    pros::delay(2000); 
    chassis.moveToPose(-5.46, 5.03, -54.75, 1000, {.forwards = false, .earlyExitRange = .5});*/


    /*cascade(-CASCADE_SPEED, 500); 
    cascade(CASCADE_SPEED, 500); 
    chassis.moveToPose(0, 0, 0, 2000, {.forwards = false, .earlyExitRange = .5});
    pros::delay(2000); 
    chassis.moveToPose(-5.46, 5.03, -54.75, 5000, {.forwards = false, .earlyExitRange = .5});
    pros::delay(2000); 
    chassis.moveToPose(3.35, -0.95, -61.48, 5000, {.forwards = false, .earlyExitRange = .5});
    pros::delay(2000); 
    chassis.moveToPose(-5.46, 5.03, -54.75, 5000, {.forwards = false, .earlyExitRange = .5});
    pros::delay(2000); 
    chassis.moveToPose(3.35, -0.95, -61.48, 5000, {.forwards = false, .earlyExitRange = .5});*/
    
    //cascade(CASCADE_SPEED, 1000);
    /*chassis.moveToPoint(11.73, 2.22, 1000, {.forwards = false, .earlyExitRange = 2});
    chassis.turnToHeading(85, 1000);
    chassis.moveToPoint(-6, .36, 1000, {.forwards = false, .minSpeed = 80});
    chassis.moveToPoint(3, .36, 1000, {.forwards = true});
    chassis.moveToPoint(-6, .36, 1000, {.forwards = false, .minSpeed = 80});**/
}
    /*chassis.turnToHeading(85, 1000);
    chassis.moveToPoint(-6, .36, 1000, {.forwards = false, .minSpeed = 80});
    chassis.moveToPoint(3, .36, 1000, {.forwards = true});
    chassis.moveToPoint(-6, .36, 1000, {.forwards = false, .minSpeed = 80});*/
    /*chassis.moveToPose(0, 0, 0, 2000, {.forwards = false, .earlyExitRange = .5});
    chassis.moveToPose(-15.25, 14.29, -50.44, 2000, {.earlyExitRange=.5}); 
    clawPiston.set_value(true);
    pros::delay(2000);
    clawPiston.set_value(false);*/
    /*toggles twice
    chassis.moveToPoint(11.73, 2.22, 1000, {.forwards = false, .earlyExitRange = 2});
    chassis.turnToHeading(85, 1000);
    chassis.moveToPoint(-6, .36, 1000, {.forwards = false, .minSpeed = 80});
    chassis.moveToPoint(3, .36, 1000, {.forwards = true});
    chassis.moveToPoint(-6, .36, 1000, {.forwards = false, .minSpeed = 80});
}*/
/*void skills(){
    chassis.setPose(0, 0, 0);
    chassis.moveToPose(-3, 14.33, -41.58, 2000, {.earlyExitRange = .5}); 
    pros::delay(2000); 
    clawPiston.set_value(true);
    pros::delay(2000); 
    cascade(-CASCADE_SPEED, 700); 
    chassis.moveToPose(0, 0, 0, 2000, {.forwards = false, .earlyExitRange = .5}); 
    chassis.moveToPose(-33.58, 16.76, -58.28, 2000, {.forwards = false, .earlyExitRange = .5}); 

    //chassis.moveToPose(2000, {.earlyExitRange = .5}))
}*/

/*void toggle_pin() {
chassis.moveToPoint(11.73, 2.22, 1000, {.forwards = false, .earlyExitRange = 2});
    chassis.turnToHeading(85, 1000);
    chassis.moveToPoint(-6, .36, 1000, {.forwards = false, .minSpeed = 80});
    chassis.moveToPoint(3, .36, 1000, {.forwards = true});
    chassis.moveToPoint(-6, .36, 1000, {.forwards = false, .minSpeed = 80});
}*/

void autonomous() {
    redRight();
    //redLeft(); // does one time
    //skills(); 
    //toggle_pin(); 
}

/**
 * Runs in driver control
 */
void opcontrol() {
    bool l1Pressed = false;
    bool pistonExtended = false;
    //claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    cascade1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    while (true) {

        // Controller
        int leftY = deadband(
            controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y)
        );

        int rightX = deadband(
            controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X)
        );

        // Arcade drive
        int leftPower = leftY - rightX * 0.9;
        int rightPower = leftY + rightX * 0.9;

        // Limit motor power
        if (leftPower > 127) leftPower = 127;
        if (leftPower < -127) leftPower = -127;

        if (rightPower > 127) rightPower = 127;
        if (rightPower < -127) rightPower = -127;

        // Blue drivetrain motors
        leftMotors.move(leftPower);
        rightMotors.move(rightPower);

        // Green drivetrain motors
        leftGreen.move(leftPower);
        rightGreen.move(rightPower);
         
        // Mechanisms
        /*if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
        clawPiston.set_value(false);   // extend piston*/
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
        if (!l1Pressed) {
        pistonExtended = !pistonExtended;
        clawPiston.set_value(!pistonExtended);
        l1Pressed = true;
        }
    } else {
        l1Pressed = false;
    }
        /*else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
        clawPiston.set_value(true);  // retract piston
        //pros::delay(1000); */
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
        toggles.move_velocity(-200); 
        }

        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            cascade1.move_velocity(-CASCADE_SPEED);
            cascade2.move_velocity(-CASCADE_SPEED);
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            cascade1.move_velocity(CASCADE_SPEED);
            cascade2.move_velocity(CASCADE_SPEED);
        }
        else {
            cascade1.move_velocity(0);
            cascade2.move_velocity(0);
            //claw.move_velocity(0);
        }

        pros::delay(10);
    }

}

        /* Mechanisms
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            claw.move_velocity(-200);
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            claw.move_velocity(200);
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            cascade1.move_velocity(-200);
            cascade2.move_velocity(-200);
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            cascade1.move_velocity(200);
            cascade2.move_velocity(200);
        }
        else {
            cascade1.move_velocity(0);
            cascade2.move_velocity(0);
            claw.move_velocity(0);
        }

        pros::delay(10);
    }
} */

