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
pros::MotorGroup leftMotors({-20, -8}, pros::MotorGearset::blue);
pros::MotorGroup rightMotors({11, 2}, pros::MotorGearset::blue);
// Inertial Sensor on port 8
pros::Imu imu(8);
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
pros::Motor claw(16);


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
    claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    chassis.setPose(0, 0, 0);
    // makes sure claw keeps close
    claw.move_velocity(-50);
    pros::delay(200);
    claw.move_velocity(0);
    // scores pin
    cascade(-200, 700);
    chassis.moveToPose(11, 22, 5, 2000, {.earlyExitRange = .5}); 
    pros::delay(3000); 
    cascade(200, 800);
    pros::delay(200);
    claw.move_velocity(200); 
    pros::delay(50);
    // toggle twice */
    chassis.moveToPoint(11.73, 2.22, 1000, {.forwards = false, .earlyExitRange = 2});
    chassis.turnToHeading(85, 1000);
    chassis.moveToPoint(-6, .36, 1000, {.forwards = false, .minSpeed = 80});
    chassis.moveToPoint(3, .36, 1000, {.forwards = true});
    chassis.moveToPoint(-6, .36, 1000, {.forwards = false, .minSpeed = 80});
}
void skills(){
    //chassis.turnToHeading(105, 500);
    //pros::delay(50); 
    chassis.moveToPose(-33.68, 15.53, -66.62, 3000);

}

void toggle_pin() {
chassis.moveToPoint(11.73, 2.22, 1000, {.forwards = false, .earlyExitRange = 2});
    chassis.turnToHeading(85, 1000);
    chassis.moveToPoint(-6, .36, 1000, {.forwards = false, .minSpeed = 80});
    chassis.moveToPoint(3, .36, 1000, {.forwards = true});
    chassis.moveToPoint(-6, .36, 1000, {.forwards = false, .minSpeed = 80});
}

void autonomous() {
    //redRight();
    //redLeft(); // does one time
    //skills();
    toggle_pin(); 
}

/**
 * Runs in driver control
 */
void opcontrol() {
    claw.set_brake_mode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD); 
    cascade1.set_brake_mode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD); 
    cascade2.set_brake_mode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD); 
    //controller
    //loop to continously update motors
    chassis.setBrakeMode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_COAST); 
    while (true) {
        // get joystick positions
        int leftY = deadband(controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y));
        int rightX = deadband(controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X));
        // move the chassis with curvature drive
        chassis.arcade(leftY, 0.9 * rightX);
        // buttons for controller
        // Control Intake using shoulder buttons (L1/L2)
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            claw.move_velocity(-200);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            claw.move_velocity(200);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            cascade1.move_velocity(-200);
            cascade2.move_velocity(-200);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            cascade1.move_velocity(200);
            cascade2.move_velocity(200);
        } else {
            cascade1.move_velocity(0);
            cascade2.move_velocity(0);
            claw.move_velocity(0);
        }
        // delay to save resources
        pros::delay(10);
    }
}
