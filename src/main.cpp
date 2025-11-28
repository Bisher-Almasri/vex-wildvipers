#include "main.h"
#include "pros/abstract_motor.hpp"
#include "lemlib/api.hpp"
#include "pros/adi.hpp"
#include "pros/imu.hpp"
#include "pros/misc.h"

const int DEADBAND = 8;
const int SLEW_STEP  = 5;

// drivetrain motors
pros::MotorGroup left_mg({1, 2, 3});    
pros::MotorGroup right_mg({4, 5, 6}); 

// intake + outtake motors
pros::Motor intake(7);   // intake motor
pros::Motor outtake(8);  // outtake motor

pros::adi::DigitalOut piston('A');
pros::adi::DigitalOut piston2('B');


bool pistonState = false;
bool lastPress = false;

// drivetrain
lemlib::Drivetrain drivetrain(
    &left_mg,
    &right_mg,
    10,
    lemlib::Omniwheel::NEW_4,
    360,
    2
);

// imu
pros::Imu imu(10);

// odom sensors
lemlib::OdomSensors sensors(
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    &imu
);

// PID settings
lemlib::ControllerSettings lateral_controller(
    10, 0, 3, 3,
    1, 100,
    3, 500,
    20
);

lemlib::ControllerSettings angular_controller(
    2, 0, 10, 3,
    1, 100,
    3, 500,
    0
);

// chassis
lemlib::Chassis chassis(
    drivetrain,
    lateral_controller,
    angular_controller,
    sensors
);

pros::Controller controller(pros::E_CONTROLLER_MASTER);

// lcd test callback
void on_center_button() {
    static bool pressed = false;
    pressed = !pressed;
    if (pressed) {
        pros::lcd::set_text(2, "I was pressed!");
    } else {
        pros::lcd::clear_line(2);
    }
}

void initialize() {
    pros::lcd::initialize();
    pros::lcd::set_text(1, "Hello PROS User!");
    pros::lcd::register_btn1_cb(on_center_button);
}

void disabled() {
	
}
void competition_initialize() {

}

void autonomous() {
    chassis.setPose(0, 0, 0);
    chassis.turnToHeading(90, 100000);
}

void opcontrol() {
    while (true) {

        // --- DRIVE CONTROL ---
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int leftX = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);

        // move the robot
        chassis.arcade(leftY, leftX);

        // --- INTAKE CONTROL ---
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            intake.move(127);   // intake forward
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            intake.move(-127);  // intake backward
        } else {
            intake.move(0);     // stop
        }

        // --- OUTTAKE CONTROL ---
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            outtake.move_velocity(200);  // outtake forward
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            outtake.move_velocity(-200); // outtake reverse
        } else {
            outtake.move_velocity(0);    // stop
        }

		bool pressed = controller.get_digital(pros::E_CONTROLLER_DIGITAL_A);

        if (pressed && !lastPress) {
            // Toggle the piston
            pistonState = !pistonState;
            piston.set_value(pistonState);
        }

        lastPress = pressed;


        pros::delay(25);
    }
}
