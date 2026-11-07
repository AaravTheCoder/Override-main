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
#include "pros/distance.hpp"

// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);
// motor groups
pros::MotorGroup leftMotors({20, 11}, pros::MotorGearset::blue);
pros::MotorGroup rightMotors({-7, -2}, pros::MotorGearset::blue);
pros::Motor leftGreen(15, pros::MotorGearset::green); 
pros::Motor rightGreen(-6, pros::MotorGearset::green); 

//distance sensor port 12
pros::Distance distanceSensor(12);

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
pros::Motor intake(16); 
pros::adi::DigitalOut clawPiston('A');
const int CASCADE_SPEED = 120;


void initialize() {
    chassis.calibrate();

pros::Task screenTask([]() {
    while (true) {
        lemlib::Pose pose = chassis.getPose();

        // Display robot coordinates
        pros::screen::print(pros::E_TEXT_MEDIUM, 1, "X: %.2f", pose.x);
        pros::screen::print(pros::E_TEXT_MEDIUM, 2, "Y: %.2f", pose.y);
        pros::screen::print(pros::E_TEXT_MEDIUM, 3, "Theta: %.2f", pose.theta);

        // Display distance sensor reading
        int distance = distanceSensor.get_distance();
        pros::screen::print(pros::E_TEXT_MEDIUM, 4, "Distance: %d mm", distance);

        pros::delay(100);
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

 chassis.setPose(0, 0, 0);

    chassis.moveToPose(-0.08, 9, 0.54, 2000);
    pros::delay(500);

    cascade(-200, 300); 
    pros::delay(300); 

    cascade(200, 300); 
    pros::delay(300); 

    intake.move_velocity(-200); 
    pros::delay(1200); 
    
    intake.move_velocity(0); 
    pros::delay(200); 

    chassis.moveToPose(0, 0, 0, 1000,{.forwards = false, .earlyExitRange = 0.5});
    pros::delay(300); 

    // Turn right 60 degrees
    chassis.turnToHeading(-60, 1000);
    pros::delay(300); 

    // Move forward 10 inches
    double x = chassis.getPose().x;
    double y = chassis.getPose().y;
    double angle = chassis.getPose().theta * M_PI / 180.0;

    double targetX = x + 10 * sin(angle);
    double targetY = y + 10 * cos(angle);

    chassis.moveToPoint(targetX, targetY, 800);
    pros::delay(300);

    // Move backward 14 inches
    x = chassis.getPose().x;
    y = chassis.getPose().y;
    angle = chassis.getPose().theta * M_PI / 180.0;

    targetX = x - 14 * sin(angle);
    targetY = y - 14 * cos(angle);

    chassis.moveToPoint(targetX, targetY, 800,
        {.forwards = false});
    pros::delay(300);

    // Move forward 10 inches again
    x = chassis.getPose().x;
    y = chassis.getPose().y;
    angle = chassis.getPose().theta * M_PI / 180.0;

    targetX = x + 10 * sin(angle);
    targetY = y + 10 * cos(angle);

    chassis.moveToPoint(targetX, targetY, 800);
    pros::delay(300);

    // Move backward 14 inches again
    x = chassis.getPose().x;
    y = chassis.getPose().y;
    angle = chassis.getPose().theta * M_PI / 180.0;

    targetX = x - 14 * sin(angle);
    targetY = y - 14 * cos(angle);

    chassis.moveToPoint(targetX, targetY, 800,
        {.forwards = false});

    pros::delay(300); 
    //move forward 10 inches again 
    x = chassis.getPose().x;
    y = chassis.getPose().y;
    angle = chassis.getPose().theta * M_PI / 180.0;

    targetX = x + 10 * sin(angle);
    targetY = y + 10 * cos(angle);

    chassis.moveToPoint(targetX, targetY, 800);
    pros::delay(400);
   // Turn 45 degrees right 
chassis.turnToHeading(-20, 1000);
pros::delay(300); 
intake.move_velocity(200);     
pros::delay(1000); 
// Move forward 5 inches in the new direction
    x = chassis.getPose().x;
    y = chassis.getPose().y;
    angle = chassis.getPose().theta * M_PI / 180.0;

    targetX = x + 7 * sin(angle);
    targetY = y + 7 * cos(angle);

    chassis.moveToPoint(targetX, targetY, 800);
    pros::delay(200); 
    intake.move_velocity(0); 
}


void redRight() {
        /*int current_distance = distance_sensor.get();
    
    // Check if an object is closer than 150mm (approx 6 inches)
    if (current_distance < 150) {
        // Trigger an intake, stop the chassis, or switch states
    }*/

    chassis.setPose(0, 0, 0);

    chassis.moveToPose(-0.08, 8.5, 0.54, 2000);
    pros::delay(300);
    cascade(-200, 500); 
    pros::delay(300);
    cascade(200, 300); 
    pros::delay(300); 

    intake.move_velocity(-200); 
    pros::delay(1500); 
    
    intake.move_velocity(0); 
    pros::delay(200); 

    //cascade(-200, 800);
    //pros::delay(300);

    //cascade(200, 800);
    //pros::delay(300);

    chassis.moveToPose(0, 0, 0, 1000,
        {.forwards = false, .earlyExitRange = 0.5});
    pros::delay(300); 

    // Turn right 60 degrees
    chassis.turnToHeading(60, 1000);
    pros::delay(300); 

    // Move forward 10 inches
    double x = chassis.getPose().x;
    double y = chassis.getPose().y;
    double angle = chassis.getPose().theta * M_PI / 180.0;

    double targetX = x + 10 * sin(angle);
    double targetY = y + 10 * cos(angle);

    chassis.moveToPoint(targetX, targetY, 800);
    pros::delay(300);

    // Move backward 14 inches
    x = chassis.getPose().x;
    y = chassis.getPose().y;
    angle = chassis.getPose().theta * M_PI / 180.0;

    targetX = x - 14 * sin(angle);
    targetY = y - 14 * cos(angle);

    chassis.moveToPoint(targetX, targetY, 800,
        {.forwards = false});
    pros::delay(300);

    // Move forward 10 inches again
    x = chassis.getPose().x;
    y = chassis.getPose().y;
    angle = chassis.getPose().theta * M_PI / 180.0;

    targetX = x + 10 * sin(angle);
    targetY = y + 10 * cos(angle);

    chassis.moveToPoint(targetX, targetY, 800);
    pros::delay(300);

    // Move backward 14 inches again
    x = chassis.getPose().x;
    y = chassis.getPose().y;
    angle = chassis.getPose().theta * M_PI / 180.0;

    targetX = x - 14 * sin(angle);
    targetY = y - 14 * cos(angle);

    chassis.moveToPoint(targetX, targetY, 800,
        {.forwards = false});

    pros::delay(300); 
    //move forward 10 inches again 
    x = chassis.getPose().x;
    y = chassis.getPose().y;
    angle = chassis.getPose().theta * M_PI / 180.0;

    targetX = x + 10 * sin(angle);
    targetY = y + 10 * cos(angle);

    chassis.moveToPoint(targetX, targetY, 800);
    pros::delay(300);
   // Turn 50 degrees right
chassis.turnToHeading(-48, 1000);
pros::delay(300); 
intake.move_velocity(200);     
pros::delay(300); 
// Move forward 7 inches in the new direction
    x = chassis.getPose().x;
    y = chassis.getPose().y;
    angle = chassis.getPose().theta * M_PI / 180.0;

    targetX = x + 7 * sin(angle);
    targetY = y + 7 * cos(angle); 

    chassis.moveToPoint(targetX, targetY, 1100); 
    pros::delay(500); 
    cascade(-200, 500); 
    chassis.turnToHeading(-140, 600);
    pros::delay(300); 
    intake.move_velocity(0);
    x = chassis.getPose().x;
    y = chassis.getPose().y;
    angle = chassis.getPose().theta * M_PI / 180.0;

    targetX = x + 10 * sin(angle);
    targetY = y + 10 * cos(angle);

    chassis.moveToPoint(targetX, targetY, 1100);
    pros::delay(300);


    /*chassis.turnToHeading(-137, 1000);
    pros::delay(200); 
//move forward 5 in 
     x = chassis.getPose().x;
    y = chassis.getPose().y;
    angle = chassis.getPose().theta * M_PI / 180.0;

    targetX = x + 5 * sin(angle);
    targetY = y + 5 * cos(angle);

    chassis.moveToPoint(targetX, targetY, 800);
    pros::delay(200); */
}


/*void skills(){
    chassis.setPose(0, 0, 0);

    chassis.moveToPose(-0.08, 7.81, 0.54, 2000);
    pros::delay(2000);

    clawPiston.set_value(true);
    pros::delay(2000);

    cascade(-200, 800);
    pros::delay(1000);

    chassis.moveToPose(0, 0, 0, 1000,
        {.forwards = false, .earlyExitRange = 0.5});
    pros::delay(1000);

    cascade(200, 800);
    pros::delay(1000);  

    // Turn right 60 degrees
    chassis.turnToHeading(60, 2000);
    pros::delay(1000); 

    // Move forward 10 inches
    double x = chassis.getPose().x;
    double y = chassis.getPose().y;
    double angle = chassis.getPose().theta * M_PI / 180.0;

    double targetX = x + 10 * sin(angle);
    double targetY = y + 10 * cos(angle);

    chassis.moveToPoint(targetX, targetY, 800);
    pros::delay(500);

    // Move backward 14 inches
    x = chassis.getPose().x;
    y = chassis.getPose().y;
    angle = chassis.getPose().theta * M_PI / 180.0;

    targetX = x - 14 * sin(angle);
    targetY = y - 14 * cos(angle);

    chassis.moveToPoint(targetX, targetY, 800,
        {.forwards = false});
    pros::delay(500);

    // Move forward 10 inches again
    x = chassis.getPose().x;
    y = chassis.getPose().y;
    angle = chassis.getPose().theta * M_PI / 180.0;

    targetX = x + 10 * sin(angle);
    targetY = y + 10 * cos(angle);

    chassis.moveToPoint(targetX, targetY, 800);
    pros::delay(500);

    // Move backward 14 inches again
    x = chassis.getPose().x;
    y = chassis.getPose().y;
    angle = chassis.getPose().theta * M_PI / 180.0;

    targetX = x - 14 * sin(angle);
    targetY = y - 14 * cos(angle);

    chassis.moveToPoint(targetX, targetY, 800,
        {.forwards = false});

    pros::delay(500); 
    x = chassis.getPose().x;
    y = chassis.getPose().y;
    angle = chassis.getPose().theta * M_PI / 180.0;

    targetX = x + 20 * sin(angle);
    targetY = y + 20 * cos(angle);

    chassis.moveToPoint(targetX, targetY, 800);
    pros::delay(500);
}
}*/

void autonomous() {
    redRight();
    //redLeft(); // does one time
    //skills(); 
}

/**
 * Runs in driver control
 */
void opcontrol() {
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
         // Claw piston: L1 extends, L2 retracts
        /*if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            clawPiston.set_value(false);  // Extend claw
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            clawPiston.set_value(true);   // Retract claw
        }*/
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            intake.move_velocity(200); 
        }

        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            intake.move_velocity(-200);
        }
        else {
            intake.move_velocity(0);
        }
        /* Toggles motor: Button A
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_A)) {
            toggles.move_velocity(200);
        }
        else {
            toggles.move_velocity(0);
        }*/

        // Lift mechanism: R1 and R2
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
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
        }

    cascade1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    
        pros::delay(10);
    }

}


