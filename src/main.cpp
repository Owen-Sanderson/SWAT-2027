#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/pid.hpp"
#include "lemlib/util.hpp"
#include "liblvgl/llemu.h"
#include "liblvgl/llemu.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/adi.h"
#include "pros/adi.hpp"
#include "pros/colors.hpp"
#include "pros/distance.hpp"
#include "pros/misc.h"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/motors.h"
#include "pros/optical.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.h"
#include "pros/rtos.hpp"
#include <ctime>


// motor groups
pros::MotorGroup leftMotors({-11,-12,13 },pros::MotorGearset::blue); // left motor group - ports 3 (reversed), 4, 5 (reversed)
pros::MotorGroup rightMotors({20,19 ,-18 }, pros::MotorGearset::blue); // right motor group - ports 6, 7, 9 (reversed)


// Inertial Sensor on port 10
pros::Imu imu(7);

// tracking wheels
// horizontal tracking wheel encoder. Rotation sensor, port 20, not reversed
pros::Rotation horizontalEnc(-14);
// vertical tracking wheel encoder. Rotation sensor, port 11, reversed
pros::Rotation verticalEnc(5);
// horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_2, -1.375,1);
// vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_275, 0.5,1);

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors, // left motor group
                              &rightMotors, // right motor group
                              11, // 10 inch track width
                              lemlib::Omniwheel::NEW_325, // using new 4" omnis
                              450, // drivetrain rpm is 360
                              2 // horizontal drift is 2. If we had traction wheels, it would have been 8
);

// odometry settings
lemlib::OdomSensors sensors(nullptr, // vertical tracking wheel 1, set to null
                            nullptr, // vertical tracking wheel 2, set to nullptr as we are using IMEs
                            &horizontal, // horizontal tracking wheel 1
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);

// lateral PID controller
lemlib::ControllerSettings lateral_controller(5.5, // proportional gain (kP)
                                              0.0, // integral gain (kI)
                                              2.50, // derivative gain (kD)
                                              10, // anti windup
                                              0.1, // small error range, in inches
                                              0, // small error range timeout, in milliseconds
                                              0, // large error range, in inches
                                              0, // large error range timeout, in milliseconds
                                              2 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(1.7, // proportional gain (kP)
                                              0.01, // integral gain (kI)
                                              20, // derivative gain (kD)
                                              0, // anti windup
                                              .01, // small error range, in degrees
                                              0, // small error range timeout, in milliseconds
                                              0, // large error range, in degrees
                                              0, // large error range timeout, in milliseconds
                                              4 // maximum acceleration (slew)
);

lemlib::ExpoDriveCurve throttle_curve(0,
    0,
    1.025);

// create the chassis
lemlib::Chassis chassis(drivetrain, // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors // odometry sensors
);

//Distance Reset Sensors
pros::v5::Distance distanceLeft(8);
pros::v5::Distance distanceRight(9);
pros::v5::Distance distanceBack(10);

//OFFSETS
int offsetLeft = 5;
int offsetRight = 5;
int offsetBack = 4;

double leftDistanceReading = (distanceLeft.get_distance() / 10 / 2.54) + offsetLeft;
double rightDistanceReading = (distanceRight.get_distance() / 10 / 2.54) + offsetRight; 
double backDistanceReading = (distanceBack.get_distance() / 10 / 2.54) + offsetBack;  




pros::Controller controller(pros::E_CONTROLLER_MASTER);
pros::v5::Motor intake(-2);
pros::v5::Motor scorer(1);
pros::v5::Motor counterRoller(4);
pros::adi::DigitalOut wing(1);
pros::adi::DigitalOut hood(2);

pros::adi::DigitalOut matchloader(3);
pros::adi::DigitalOut descore(4);
pros::adi::DigitalOut bottom(5);

bool score_blocks;
bool sort_blocks;

void intakeOn(){
    intake.move_velocity(300);
            scorer.move_velocity(1000);
            counterRoller.move_velocity(-1000);
    
}
void score(){
    intake.move_velocity(1000);
    scorer.move_velocity(1000);
    counterRoller.move_velocity(-1000);
    hood.set_value(true);
}

void midScore(){
    intake.move_velocity(1000);
            scorer.move_velocity(-1000);
            counterRoller.move_velocity(-1000);
            
            descore.set_value(true);  
}

void slowMidScore(){
    
    intake.move_velocity(-100);
    counterRoller.move_velocity(-60);
}

void intakeHold(){
    intake.move_velocity(1000);
    scorer.move_velocity(1000);
    counterRoller.move_velocity(-1000);
}
void intakeOff(){
    intake.brake();
    scorer.brake();
    counterRoller.brake();

}

void intakeRev(){
    intake.move_velocity(-200);
            scorer.move_velocity(-1000);
            counterRoller.move_velocity(200);
            bottom.set_value(true);
}

bool wingToggle;
void wingController(){
    while(true){
    if(wingToggle == true){
        wingToggle = false;
    }if(wingToggle == false){
        wingToggle = true;
    }
    pros::Task::delay(15);
  }
}

void opcontrol() {
    // loop forever
    bool wingToggle = false;
    while (true) {
        
        
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int leftX = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);

        // move the robot
        chassis.arcade(leftY, leftX);

        

        
        if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)){
            intake.move_velocity(1000);
            scorer.move_velocity(1000);
            counterRoller.move_velocity(-1000);
            hood.set_value(false);
        }
        else if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)){
            intake.move_velocity(1000);
            scorer.move_velocity(1000);
            counterRoller.move_velocity(-1000);
            hood.set_value(true);
            
        
        }
        else if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)){
            intake.move_velocity(-1000);
            scorer.move_velocity(-1000);
            counterRoller.move_velocity(1000);
            bottom.set_value(true);
        }else if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_A)){
            intake.move_velocity(1000);
            scorer.move_velocity(-1000);
            counterRoller.move_velocity(-1000);
           
            descore.set_value(true);  
        }
        else{
            intake.brake();
            scorer.brake();
            counterRoller.brake();
            bottom.set_value(false);
        
            hood.set_value(false);
            descore.set_value(false);

        }


        

        if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)){
            matchloader.set_value(true);
        }else{
            matchloader.set_value(false);
        }

        if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)){
            wing.set_value(false);
        }else{
            wing.set_value(true);
        }

        

        if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_A)){

        }

        

        // delay to save resources
        pros::delay(10);
    }
}


int colorSelector;

void cycleColor(){
    colorSelector ++;
    if(colorSelector == 7){
        colorSelector = 0;
    }
}
//-----------------------------------------------------------

//auton selector
int auto_selected;

void cycleAuton(){
    auto_selected ++;
    if(auto_selected == 9){
        auto_selected = 0;
    }
}









void autonomous() {
    
    

     //if(auto_selected == 0){
        


    
     //}
    
     

    if(auto_selected == 1){//right side 4
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        chassis.setPose((0 + (distanceLeft.get_distance() / 10 / 2.54 + 1)), (0 + distanceBack.get_distance() / 10 / 2.54 + 3.5), 0);
        intakeHold();
        chassis.moveToPoint(20,25,1000,{.forwards = false, .minSpeed = 40});
        matchloader.set_value(true);
        chassis.waitUntilDone();
        chassis.turnToHeading(-89,500);
        chassis.waitUntilDone();
        chassis.setPose(chassis.getPose().x, distanceLeft.get_distance() / 10 / 2.54 / + 1, chassis.getPose().theta);
        chassis.moveToPoint(5,19,1000);
        pros::delay(1000);
        matchloader.set_value(false);
        chassis.moveToPoint(50,19.5,1500,{.forwards = false, .minSpeed = 50});
        pros::delay(1000);
        score();
        pros::delay(1000);
        intakeOff();
        chassis.turnToHeading(-135,800);
        chassis.moveToPoint(38,3,800,{.minSpeed = 50, .earlyExitRange = 2});
        chassis.turnToHeading(-88,500);
        chassis.moveToPose(70,5.5,-90,2500,{.forwards = false, .lead = 0.1, .minSpeed = 60});
        chassis.turnToHeading(0,10000, {.maxSpeed = 30});
       
        
    }

    if(auto_selected == 2){
    //right side 7 ball
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        chassis.setPose((144 - (distanceRight.get_distance() / 10 / 2.54 + 6.5)), (0 + distanceBack.get_distance() / 10 / 2.54 + 7.75), 0);
        intakeHold();
        chassis.moveToPoint(93,52,1000);
        pros::delay(500);
        matchloader.set_value(true);
        chassis.swingToHeading(-70,DriveSide::RIGHT,500);
        chassis.moveToPoint(121,29,1000,{.forwards = false});
        chassis.waitUntilDone();
        chassis.turnToHeading(179,500);
        chassis.waitUntilDone();
        chassis.setPose((144 - (distanceLeft.get_distance() / 10 / 2.54 + 6.5)), chassis.getPose().y, chassis.getPose().theta);
        chassis.moveToPoint(118,10,1000);
        pros::delay(1200);
        chassis.moveToPose(118,50,180,1500,{.forwards = false, .lead = 0.1,.minSpeed = 70});
        pros::delay(800);
        matchloader.set_value(false);
        intakeRev();
        pros::delay(200);
        score();
        pros::delay(1000);
        chassis.turnToHeading(135,500);
        //wing
        chassis.moveToPoint(132,30,500,{.minSpeed = 40, .earlyExitRange = 2});
        chassis.turnToHeading(180,500);
        chassis.moveToPose(132,65,-90,2500,{.forwards = false, .lead = 0.1, .minSpeed = 40});
        chassis.turnToHeading(-90,10000, {.maxSpeed = 30});


        



    
    
    }
        /**chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        chassis.setPose(0,0,0);
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
      chassis.moveToPoint(0,24.2,1000,{.maxSpeed = 100, .minSpeed = 40});
      intakeHold();
      matchloader.set_value(true);
      pros::delay(100);
      chassis.turnToHeading(90,600);
      chassis.moveToPoint(13,29,1000);
      pros::delay(2000);
      chassis.moveToPoint(0,29,1000,{.forwards = false, .maxSpeed = 70});
      chassis.moveToPose(-26,43,90,2500,{.forwards = false,  .maxSpeed = 70});
      wing.set_value(true);
      pros::delay(1000);
      matchloader.set_value(false);
      chassis.waitUntilDone();
      chassis.moveToPoint(-80,43,2000,{.forwards = false,.maxSpeed =70});
      intakeOff();
      chassis.waitUntilDone();
      pros::delay(500);
      chassis.swingToHeading(0,DriveSide::RIGHT, 1000,{.direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE});
      chassis.moveToPoint(-85,29,1000,{.forwards = false, .maxSpeed = 70});
      chassis.turnToHeading(-90,800);
      chassis.moveToPoint(-75,29,1000,{.forwards = false, .maxSpeed = 70});
      chassis.waitUntilDone();
      score();
      pros::delay(2500);
      intakeHold();
      matchloader.set_value(true);
      chassis.moveToPoint(-111,29,1500,{.maxSpeed = 50});
      chassis.waitUntilDone();
      pros::delay(2000);
      chassis.moveToPoint(-75,29,1000,{.forwards = false, .maxSpeed = 70});
      chassis.waitUntilDone();
      score();
      pros::delay(2500);
      intakeHold();
      chassis.moveToPoint(-85,29,1000,{.maxSpeed = 70});
      matchloader.set_value(false);
      chassis.turnToHeading(180,1000);
      chassis.waitUntilDone();
      chassis.moveToPoint(-88,-65,2500,{.maxSpeed = 70});
      chassis.turnToHeading(-90,800);
      chassis.moveToPoint(-112,-65,1000,{.maxSpeed = 70});
      matchloader.set_value(true);
      chassis.waitUntilDone();
      pros::delay(2000);
      chassis.moveToPoint(-100, -65, 1000,{.forwards = false, .maxSpeed = 70});
      chassis.moveToPose(-82,-80,-90,2500,{.forwards = false, .maxSpeed = 70});
      pros::delay(1000);
      matchloader.set_value(false);
      intakeOff();
      chassis.moveToPoint(-20,-80,2000,{.forwards = false, .maxSpeed = 70});
      chassis.waitUntilDone();
      chassis.swingToHeading(180,DriveSide::RIGHT,1000);
      chassis.moveToPoint(-13,-67,1000,{.forwards = false,.maxSpeed = 70});
      chassis.turnToHeading(90,1000);
      chassis.moveToPoint(-25,-68,2000,{.forwards = false, .maxSpeed = 70});
      pros::delay(1000);
      score();
      pros::delay(2500);
      intakeHold();
      matchloader.set_value(true);
      chassis.moveToPoint(12,-67.5,2000,{.maxSpeed = 50});
      chassis.waitUntilDone();
      pros::delay(2000);
      chassis.moveToPoint(-25,-67,1000,{.forwards = false, .maxSpeed = 70});
      chassis.waitUntilDone();
      score();
      pros::delay(2500);
      intakeHold();
      matchloader.set_value(false);
      chassis.moveToPose(12,-38,0,2500,{.lead = 0.3, .maxSpeed = 120, .minSpeed = 70});
      chassis.waitUntilDone();
      chassis.moveToPoint(13,-15,2000,{.maxSpeed = 127, .minSpeed = 100});

    }
 */
    if(auto_selected == 3){//Right Side quick split
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        chassis.setPose((0 + (distanceLeft.get_distance() / 10 / 2.54 + 1)), (0 + distanceBack.get_distance() / 10 / 2.54 + 3.5), 0);
        intakeHold();
        chassis.moveToPoint(20,25,1000,{.forwards = false, .minSpeed = 40});
        matchloader.set_value(true);
        chassis.waitUntilDone();
        chassis.turnToHeading(-89,500);
        chassis.waitUntilDone();
        chassis.setPose(chassis.getPose().x, distanceLeft.get_distance() / 10 / 2.54 / + 1, chassis.getPose().theta);
        chassis.moveToPoint(3,19,1100,{.maxSpeed = 50});
        pros::delay(1100);
        matchloader.set_value(false);
        chassis.moveToPoint(50,15,1500,{.forwards = false, .minSpeed = 50});
        pros::delay(1000);
        score();
        pros::delay(1200);
        hood.set_value(false);
        chassis.turnToHeading(-1,1000);
        chassis.waitUntilDone();
        chassis.setPose((0 + (distanceLeft.get_distance() / 10 / 2.54 + 1)), (0 + distanceBack.get_distance() / 10 / 2.54 + 3.5), 0);
        chassis.moveToPoint(44,46,1000);
        pros::delay(600);
        matchloader.set_value(true);
        chassis.swingToHeading(45,DriveSide::RIGHT,500);
        matchloader.set_value(true);
        pros::delay(500);
        matchloader.set_value(false);
        hood.set_value(false);
        chassis.moveToPoint(54,58,1000);
        pros::delay(500);
        intakeRev();
        pros::delay(1500);
        chassis.moveToPose(35,14,0,1200,{.forwards = false, .lead = 0.4, .minSpeed = 90});
        chassis.swingToHeading(-90, DriveSide::RIGHT, 500);
        chassis.moveToPose(60,8.5,-90,2500,{.forwards = false, .lead = 0.1, .minSpeed = 60});
        chassis.turnToHeading(0,10000, {.maxSpeed = 30});
       

    


        
        
    }

    if(auto_selected == 4){//left quick 4 ball(4)
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        chassis.setPose(144 - ((distanceRight.get_distance() / 10 / 2.54 + 6.5)), (0 + distanceBack.get_distance() / 10 / 2.54 + 7.75), 0);
        intakeHold();
        matchloader.set_value(true);
      
        chassis.moveToPoint(120,29.5,800,{.forwards = false, .minSpeed = 40});
        chassis.waitUntilDone();
        chassis.turnToHeading(90,500);
        chassis.moveToPoint(135,29,1000);
        pros::delay(1000);
        chassis.moveToPose(75,29,90,1000,{.forwards = false, .lead = 0.1,.minSpeed = 80});
        pros::delay(750);
        matchloader.set_value(false);
        score();
        pros::delay(1000);
        intakeOff();
        matchloader.set_value(false);
        chassis.turnToHeading(30,500);
        chassis.moveToPoint(96,38,800,{.minSpeed = 60});
        chassis.turnToHeading(91,500);
        chassis.moveToPose(71,38.5,91,1200,{.forwards = false, .lead = 0.1, .maxSpeed = 80});
        chassis.turnToHeading(-180,8000,{.maxSpeed = 20});
        
    


       
    }
    

if(auto_selected == 5){//left 7 ball (5)
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        chassis.setPose(144 - ((distanceBack.get_distance() / 10 / 2.54 + 7.75)), (0 + distanceLeft.get_distance() / 10 / 2.54 + 6.5), -90);
        intakeHold();
        chassis.moveToPoint(93,49,1000);
        pros::delay(700);
        matchloader.set_value(true);
        chassis.swingToHeading(-45,DriveSide::LEFT,500);
        chassis.moveToPoint(114,26,1000,{.forwards = false, .minSpeed = 40});
        chassis.waitUntilDone();
        chassis.turnToHeading(90,500);
        chassis.moveToPoint(134,25,1100,{.maxSpeed = 50});
        chassis.moveToPose(80,26,90,2500,{.forwards = false, .lead = 0.1,.minSpeed = 80});
        pros::delay(1000);
        score();
        pros::delay(1200);
        intakeOff();
        chassis.turnToHeading(30,500);
        chassis.moveToPoint(90,39.5,800);
        chassis.turnToHeading(90,500);
        chassis.moveToPose(53,35,-270,600,{.forwards = false, .lead = 0.1, .minSpeed = 60});
        chassis.turnToHeading(-180,8000,{.maxSpeed = 20});
        
    

}

if(auto_selected == 6){//left split (6) CHANGE BACK TO 6 !!!!!!!!
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        chassis.setPose(144 - ((distanceBack.get_distance() / 10 / 2.54 + 7.75)), (0 + distanceLeft.get_distance() / 10 / 2.54 + 6.5), -90);
        intakeHold();
        chassis.moveToPoint(93,50,1000);
        pros::delay(700);
        matchloader.set_value(true);
        chassis.swingToHeading(-45,DriveSide::LEFT,500);
        chassis.moveToPoint(100,24,800,{.forwards = false, .minSpeed = 40});
        chassis.turnToHeading(90,500);
        //chassis.moveToPoint(130,27,1000);
        chassis.moveToPose(80,24,90,1000,{.forwards = false, .lead = 0.1,.minSpeed = 80});
        pros::delay(750);
        score();
        pros::delay(1000);
        hood.set_value(false);
        hood.set_value(false);
        chassis.moveToPoint(130.5,24,1800,{.maxSpeed = 40});
        pros::delay(2000);
        chassis.moveToPoint(115,25,1000,{.forwards = false});
        chassis.turnToPoint(74,67,500,{.forwards = false});
        chassis.moveToPose(74,67,-135,2000,{.forwards = false, .lead = 0.1,.minSpeed = 40});
        matchloader.set_value(false);
        pros::delay(1000);
        intakeRev();
        pros::delay(400);
        intakeOff();
        pros::delay(200);
        midScore();
        pros::delay(1000);
        wing.set_value(true);
        chassis.moveToPose(105,38.5,90,1500,{.minSpeed = 50});
        chassis.turnToHeading(86,500);
        wing.set_value(false);
        chassis.moveToPoint(53,35,600,{.forwards = false, .minSpeed = 60});
        chassis.turnToHeading(-180,5000,{.maxSpeed = 20});
        

}
    

if(auto_selected == 7){
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    chassis.moveToPoint(0,25.2,1000,{.maxSpeed = 100, .minSpeed = 40});
    intakeHold();
    chassis.waitUntilDone();
    pros::delay(100);
    chassis.turnToHeading(-90,600);
    chassis.waitUntilDone();
    matchloader.set_value(true);
    pros::delay(200);
    chassis.moveToPoint(-12.5,30,1000);
    pros::delay(1000);
    chassis.moveToPose(25,29,-90,1500,{.forwards = false,.lead = 0.1, .maxSpeed = 100, .minSpeed = 70});
    pros::delay(800);
    score();
    matchloader.set_value(false);
    pros::delay(600);
    intakeHold();
    chassis.moveToPoint(14,29,800);
    chassis.swingToPoint(27,4,DriveSide::LEFT,1000);
    intakeHold();
    chassis.moveToPoint(27,4,1000,{.minSpeed = 40});
    pros::delay(600);
    matchloader.set_value(true);
    pros::delay(300);
    matchloader.set_value(false);
    chassis.turnToPoint(37.5,-8,800,{.forwards = false});
    chassis.moveToPoint(37.5,-8,1500,{.forwards = false, .minSpeed = 50});
    pros::delay(800);
    midScore();
    pros::delay(1500);
    intakeOff();
    chassis.moveToPoint(33,-3,1000);
    
    chassis.moveToPoint(37.5,-8,1500,{.forwards = false, .minSpeed = 40});
    
    
}

if(auto_selected == 8){
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        chassis.setPose(0 + ((distanceLeft.get_distance() / 10 / 2.54 + 6.5)), (0 + distanceBack.get_distance() / 10 / 2.54 + 7.75), 0);
        intakeHold();
        chassis.moveToPoint(25,26,1000,{.forwards = false, .maxSpeed = 70});
        matchloader.set_value(true);
        chassis.waitUntilDone();
        chassis.turnToHeading(-90,800);
        chassis.waitUntilDone();
        chassis.setPose(chassis.getPose().x, (0 + distanceLeft.get_distance() / 10 / 2.54 + 6.5), chassis.getPose().theta);
        chassis.moveToPoint(12,24,1000);
        pros::delay(1500);
        //chassis.moveToPoint(16,24,1000,{.forwards = false});
        //hassis.moveToPoint(12,24,1000);
        pros::delay(1500);
        chassis.moveToPoint(26,24,1000,{.forwards = false});
        chassis.moveToPose(48,11,-90,2500,{.forwards = false,  .earlyExitRange = 2});
        matchloader.set_value(false);
        wing.set_value(true);
        chassis.moveToPoint(110,11,2500,{.forwards = false, .maxSpeed = 70});
        chassis.waitUntilDone();
        chassis.swingToHeading(180,DriveSide::RIGHT,1000);
        chassis.moveToPoint(110,24,1000,{.forwards = false});
        chassis.turnToHeading(90,800);
        chassis.moveToPoint(90,25,1000,{.forwards = false});
        pros::delay(1000);
        score();
        pros::delay(2000);
        matchloader.set_value(true);
        intakeOn();
        hood.set_value(false);
        //chassis.setPose(chassis.getPose().x, (0 + distanceRight.get_distance() / 10 / 2.54 + 6.5), chassis.getPose().theta);
        chassis.moveToPoint(137.5,chassis.getPose().y,1700,{.maxSpeed = 40});
        chassis.waitUntilDone();
        pros::delay(2000);
        chassis.moveToPoint(90,25,1500,{.forwards = false, .maxSpeed = 60});
        pros::delay(1500);
        score();
        pros::delay(2000);
        intakeOff();
        hood.set_value(false);
        chassis.moveToPose(105,40,0,1500,{.minSpeed = 50});
        chassis.turnToHeading(0, 1000);
        chassis.waitUntilDone();
        chassis.setPose(144 - ((distanceRight.get_distance() / 10 / 2.54 + 6.5)), (0 + distanceBack.get_distance() / 10 / 2.54 + 7.75), 0);
        chassis.moveToPoint(chassis.getPose().x, 120,2500,{.maxSpeed = 70});
        chassis.waitUntilDone();
        chassis.turnToHeading(88,800);
        chassis.waitUntilDone();
        chassis.setPose(chassis.getPose().x, (144 - (distanceLeft.get_distance() / 10 / 2.54 + 6.5)), chassis.getPose().theta);
        intakeOn();
    
        chassis.moveToPoint(137.5,120,1500,{.maxSpeed = 40});
        pros::delay(3000);
        chassis.moveToPoint(129,120,1000,{.forwards = false});
        chassis.moveToPose(90,136,90,2000,{.forwards = false, .minSpeed = 50});
        matchloader.set_value(false);
        chassis.moveToPoint(25,136,2000,{.forwards = false, .maxSpeed = 60});
        chassis.swingToHeading(0,DriveSide::RIGHT,1000);
        chassis.moveToPoint(25,124,1000,{.forwards = false});
        chassis.turnToHeading(-90,1000);
        chassis.moveToPoint(45,122,1500,{.forwards = false, .minSpeed =60});
        pros::delay(1000);
        score();
        pros::delay(2000);
        hood.set_value(false);
        intakeOn();
        matchloader.set_value(true);
        chassis.moveToPoint(10,chassis.getPose().y,1500,{.maxSpeed = 40});
        pros::delay(2500);
        chassis.moveToPoint(45,122,1500,{.forwards = false});
        matchloader.set_value(false);
        pros::delay(1000);
        score();
        pros::delay(2000);
        hood.set_value(false);
        intakeOn();
        chassis.moveToPose(4,45,180,2000,{.minSpeed = 120});
    



        
        
        



    

}
    

    
        
    


    /**chassis.moveToPoint(0,12,1500,{.maxSpeed = 70});
    chassis.turnToPoint(-12,29,1000);
    intake();
    chassis.moveToPoint(-12,29,1500,{.maxSpeed = 50});
    pros::delay(500);
    chassis.turnToPoint(-4,35,1000);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    chassis.moveToPoint(-4,35,1500, {.maxSpeed = 50});
    pros::delay(500);
    midTake();
    pros::delay(1500);
    intakeStop();
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    chassis.moveToPoint(-35,4,2500,{.forwards = false, .maxSpeed = 70});
    chassis.turnToHeading(180,1000);**/
    /**if((auto_selected == 0) & (colorSelector == 0)){//Solo AWP Red Left Side
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        chassis.moveToPoint(0, 33.5, 1500, {.maxSpeed = 70});
        chassis.waitUntilDone();
        chassis.turnToHeading(-88, 1500);
        chassis.waitUntilDone();
        pros::delay(200);
        matchLoader.set_value(true);
        pros::delay(500);
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
        intake();
        chassis.moveToPoint(-15 , 33.5, 1200, {.maxSpeed = 50});
        chassis.waitUntilDone();
        intake();
        pros::delay(1200);
        intakeStop();
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        chassis.moveToPoint(6, 33.5, 1500, {.forwards = false, .maxSpeed = 90});
        chassis.waitUntilDone();
        chassis.turnToHeading(85, 1500);
        matchLoader.set_value(false);
        aligner.set_value(true);
        chassis.moveToPoint(19, 32, 1500, {.maxSpeed = 70});
        chassis.waitUntilDone();
        score();
        pros::delay(1000);
        /**chassis.moveToPoint(3, 28, 1500, {.forwards = false, .maxSpeed = 90});
        aligner.set_value(false);
        intakeStop();
        chassis.turnToPoint(27,2, 1000);
        intake();
        chassis.moveToPoint(27,2,1500, {.maxSpeed = 90});
        chassis.waitUntilDone();
        intakeStop();
        matchLoader.set_value(true);
        aligner.set_value(true);
        chassis.moveToPoint(33,0,1500,{.maxSpeed = 70});
        intake();
        pros::delay(1200);
        chassis.moveToPoint(23,4,1500,{.forwards = false, .maxSpeed = 70});
        chassis.waitUntilDone();
        aligner.set_value(false);
        matchLoader.set_value(false);
        chassis.turnToPoint(29,-40,1000);
        chassis.moveToPoint(25,-40,1500,{.maxSpeed = 70});
        chassis.waitUntilDone();
        chassis.turnToPoint(40,-30,1000);
        chassis.moveToPoint(40,-30,1500,{.maxSpeed = 70});
        chassis.waitUntilDone();
        intakeRev();
        

    }

    if((auto_selected == 1) & (colorSelector == 0)){//Red Left Side Auto
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        intake();
        chassis.moveToPoint(0,20,1500,{.maxSpeed = 70});
        chassis.waitUntilDone();
        intakeStop();
        chassis.turnToHeading(76,1000);
        chassis.waitUntilDone();
        chassis.moveToPoint(8,25,1500,{.maxSpeed = 70});

    }

    if(auto_selected == 2){// Right Side
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        intake();
        chassis.moveToPoint(9,26,1500,{.maxSpeed = 70});
        chassis.waitUntilDone();
        pros::delay(250);
    
        
        chassis.turnToHeading(-40, 1000);
        chassis.waitUntilDone();
        chassis.moveToPoint(00,39,1500,{.maxSpeed = 70});
        intakeRev();
        pros::delay(1000);
        chassis.moveToPoint(25,10,1500,{.forwards = false, .maxSpeed = 60});
        chassis.swingToHeading(180,lemlib::DriveSide::RIGHT,1000);
        chassis.waitUntilDone();
        matchLoader.set_value(true);
        intake();
        chassis.moveToPoint(27.5,-14.5,1500,{.maxSpeed = 50});
        chassis.waitUntilDone();
        pros::delay(1500);
        chassis.moveToPoint(34,4,1500,{.forwards = false, .maxSpeed = 70});
        chassis.waitUntilDone();
        matchLoader.set_value(false);
        chassis.turnToPoint(28,25,1000);
        chassis.waitUntilDone();
        intakeStop();
        aligner.set_value(true);
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
        chassis.moveToPoint(35, 23.5, 1500, {.maxSpeed = 70});
        chassis.waitUntilDone();
        score();

    }

    if ((auto_selected == 0) & (colorSelector == 1)) {//Blue Solo AWP Left Side
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        chassis.moveToPoint(0, 31, 1500, {.maxSpeed = 70});
        chassis.waitUntilDone();
        chassis.turnToHeading(-89, 1500);
        chassis.waitUntilDone();
        pros::delay(200);
        matchLoader.set_value(true);
        pros::delay(500);
        
        chassis.moveToPoint(-14 , 31.5, 1500, {.maxSpeed = 70});
        chassis.waitUntilDone();
        intake();
        pros::delay(1800);
        intakeStop();
        chassis.moveToPoint(6, 32, 1500, {.forwards = false, .maxSpeed = 90});
        chassis.waitUntilDone();
        chassis.turnToHeading(85, 1500);
        matchLoader.set_value(false);
        chassis.moveToPoint(18, 31, 1500, {.maxSpeed = 90});
        score();
        pros::delay(800);
        chassis.moveToPoint(3, 31, 1500, {.forwards = false, .maxSpeed = 90});
        intakeStop();
        chassis.turnToPoint(27,2, 1000);
        intake();
        chassis.moveToPoint(27,2,1500, {.maxSpeed = 90});
        chassis.waitUntilDone();
        score();
    }

    if((auto_selected == 1) & (colorSelector == 1)){//Blue Left Side Auto
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        intake();
        chassis.moveToPoint(0,20,1500,{.maxSpeed = 70});
        chassis.waitUntilDone();
        intakeStop();
        chassis.turnToHeading(76,1000);
        chassis.waitUntilDone();
        chassis.moveToPoint(8,25,1500,{.maxSpeed = 70});
    }

    if((auto_selected == 2) & (colorSelector == 1)){
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        chassis.moveToPoint(0, 31, 1500, {.maxSpeed = 70});
        chassis.waitUntilDone();
        chassis.turnToHeading(89, 1500);
        chassis.waitUntilDone();
        pros::delay(200);
        matchLoader.set_value(true);
        pros::delay(500);
        
        chassis.moveToPoint(14 , 31.5, 1500, {.maxSpeed = 70});
        chassis.waitUntilDone();
        intake();
        pros::delay(1800);
        intakeStop();
        chassis.moveToPoint(-6, 32, 1500, {.forwards = false, .maxSpeed = 90});
        chassis.waitUntilDone();
        chassis.turnToHeading(85, 1500);
        matchLoader.set_value(false);
        chassis.moveToPoint(-10, 32, 1500, {.maxSpeed = 90});
        score();
        pros::delay(800);
        chassis.moveToPoint(-3, 31, 1500, {.forwards = false, .maxSpeed = 90});
        intakeStop();
        chassis.turnToPoint(-27,2, 1000);
        intake();
        chassis.moveToPoint(-27,2,1500, {.maxSpeed = 90});
    }

    if((auto_selected == 0) & (colorSelector == 2)){//Skills
        /**chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        chassis.moveToPoint(0, 32.5, 1500, {.maxSpeed = 70});
        chassis.waitUntilDone();
        chassis.turnToHeading(-90, 1500);
        chassis.waitUntilDone();
        pros::delay(200);
        matchLoader.set_value(true);
        pros::delay(500);
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
        intake();
        chassis.moveToPoint(-15 , 32.5, 1200, {.maxSpeed = 50});
        chassis.moveToPoint(-9,32.5,1200,{.forwards = false});
        chassis.moveToPoint(-15,32.5,1200,{.minSpeed = 80});
        chassis.waitUntilDone();
        intake();
        pros::delay(2800);
        intakeStop();
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        chassis.moveToPoint(6, 29, 1500, {.forwards = false, .maxSpeed = 90});
        chassis.waitUntilDone();
        chassis.turnToHeading(85, 1500);
        matchLoader.set_value(false);
        aligner.set_value(true);
        chassis.moveToPoint(19, 30, 1500, {.maxSpeed = 70});
        chassis.waitUntilDone();
        score();
        pros::delay(1000);
        chassis.moveToPoint(3, 28, 1500, {.forwards = false, .maxSpeed = 90});
        aligner.set_value(false);
        intakeStop();
        chassis.turnToPoint(27,2, 1000);
        intake();
        chassis.moveToPoint(27,2,1500, {.maxSpeed = 90});
        chassis.waitUntilDone();
        intakeStop();
        
        intakeRev();
        chassis.moveToPoint(0,15,2000,{.minSpeed = 70});

    }
        **/

}

// initialize function. Runs on program startup
void initialize() {
    chassis.calibrate();
    pros::lcd::initialize();
    pros::Task screen_task([&]() {
        while (true) {
            
        // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            

        
        

        //auton selection
            if(auto_selected == 0){
                pros::lcd::clear_line(3);
                pros::lcd::print(3, "SAWP");
            }if(auto_selected == 1){
                pros::lcd::clear_line(3);
                pros::lcd::print(3, "Right Side 4 Ball + Wing");
            }if(auto_selected == 2){
                pros::lcd::clear_line(3);
                pros::lcd::print(3, "Right Side 7 Ball + wing");
            }if(auto_selected == 3){
                pros::lcd::clear_line(3);
                pros::lcd::print(3, "Right Side Split + wing");
            }if(auto_selected == 4){
                pros::lcd::clear_line(3);
                pros::lcd::print(3, "Left 4 Ball + Wing");
            }if(auto_selected == 5){
                pros::lcd::clear_line(3);
                pros::lcd::print(3, "left 7 ball + wing");
            }if(auto_selected == 6){
                pros::lcd::clear_line(3);
                pros::lcd::print(3, "left split");
            }if(auto_selected == 7){
                pros::lcd::clear_line(3);
                pros::lcd::print(3, "left split mid hold");
            }if(auto_selected == 8){
                pros::lcd::clear_line(3);
                pros::lcd::print(3, "97 Skills");
            }
            
            

            pros::lcd::register_btn0_cb(cycleColor);
            pros::lcd::register_btn2_cb(cycleAuton);
          
            
            

            pros::delay(10);
        }
    });

   

    

    
    
}
