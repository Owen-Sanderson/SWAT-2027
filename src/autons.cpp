#include "autons.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "pros/colors.h"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include "subsystems.hpp"

void Skills() {
  // SET INTIIAL POSE
  chassis.setPose(0, 0, 0);
  cascade.tare_position();
  // disable auto clamp
  driverTrack = false;
  tracking = false;
  clampBase = false;
  // ALLIANCE COLOR
  desiredColor = 2; // RED
  overrideCascade = false;
  autoClamping = false;
  // turn toggle to color
  toggleActivated = true;
  cascadeTarget = IDLE;

  cascadeTarget = SCORE_ONE_ALLIANCE - 300;
  pros::delay(1000);
  chassis.moveToPose(-26, -17, 90, 1500,
                     {.forwards = false,
                      .lead = 0.6,
                      .maxSpeed = 65,
                      .minSpeed = 50}); // 1st red alliane pin
  toggleActivated = false;
  chassis.waitUntilDone();
  cascadeTarget = 0;
  pros::delay(100);
  clamp.set_value(true);
  pros::delay(250);

  // drive away from goal
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
  chassis.moveToPoint(-5, -15.5, 1000, {.minSpeed = 70, .earlyExitRange = 2});

  // drive to first pin on line
  chassis.turnToPoint(-19, -35, 500, {.forwards = false, .earlyExitRange = 2});
  chassis.moveToPose(
      -21.3, -38.7, 45, 1500,
      {.forwards = false, .lead = 0.1, .maxSpeed = 50, .minSpeed = 20});
  pros::delay(1150);
  closeClamp();
  chassis.waitUntilDone();
  cascadeTarget = IDLE;

  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
  chassis.swingToHeading(
      5, DriveSide::LEFT, 1000,
      {.direction = lemlib::AngularDirection::CW_CLOCKWISE, .maxSpeed = 80});
  cascadeTarget = SCORE_ONE_ALLIANCE;

  // drive to goal and score
  chassis.moveToPoint(-27.5, -19, 650, {.forwards = false, .maxSpeed = 40});
  chassis.waitUntilDone();
  cascadeTarget = IDLE;
  pros::delay(250);
  openClamp();

  chassis.moveToPoint(-29, -29, 800);
  pros::delay(500);
  cascadeTarget = 0;

  chassis.turnToPoint(-46, -18, 500, {.forwards = false});

  chassis.moveToPoint(-46, -18, 1200, {.forwards = false, .maxSpeed = 40});
  pros::delay(950);
  clamp.set_value(false);
  cascadeTarget = IDLE;

  chassis.turnToHeading(-92, 1000,
                        {.direction = lemlib::AngularDirection::CW_CLOCKWISE});
  cascadeTarget = SCORE_TWO_ALLIANCE;
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
  chassis.moveToPoint(-26, -12, 1250, {.forwards = false, .maxSpeed = 45});
  chassis.waitUntilDone();
  cascadeTarget = SCORE_ONE_ALLIANCE - 100;
  pros::delay(450);
  openClamp();

  // drive away and turn towards matchloader
  chassis.moveToPoint(-58, -17, 1200, {.maxSpeed = 60});
  pros::delay(800);
  cascadeTarget = 0;
  chassis.turnToHeading(178, 1000);
  chassis.waitUntilDone();
  pros::delay(500);

  // FIRST MATCHLOAD SEQUENCE____________________________________________

  chassis.moveToPoint(-63, -3, 1500, {.forwards = false, .maxSpeed = 50});
  chassis.waitUntilDone();
  closeClamp();
  pros::delay(250);
  cascadeTarget = IDLE;

  chassis.moveToPoint(-60, -16, 1000);
  pros::delay(600);
  cascadeTarget = SCORE_THREE_ALLIANCE;
  chassis.turnToHeading(-93, 1000);
  chassis.moveToPoint(-30, -14, 1500,
                      {.forwards = false, .maxSpeed = 50, .minSpeed = 20});
  chassis.waitUntilDone();
  cascadeTarget = SCORE_TWO_ALLIANCE - 100;
  pros::delay(550);
  openClamp();
  //--------------------------------------------------------------------------------

  // drive away and turn towards matchloader
  chassis.moveToPoint(-58, -17, 1200, {.maxSpeed = 60});
  pros::delay(800);
  cascadeTarget = 0;
  chassis.turnToHeading(178, 1000);

  // SECOND MATCHLOAD SEQUENCE____________________________________________

  chassis.moveToPoint(-62.5, -3, 1500, {.forwards = false, .maxSpeed = 50});
  chassis.waitUntilDone();
  closeClamp();
  pros::delay(250);
  cascadeTarget = IDLE;

  chassis.moveToPoint(-60, -16, 1000);
  pros::delay(600);
  cascadeTarget = SCORE_FOUR_ALLIANCE;
  chassis.turnToHeading(-93, 1000);
  chassis.moveToPoint(-30, -14, 1500,
                      {.forwards = false, .maxSpeed = 40, .minSpeed = 20});
  chassis.waitUntilDone();
  cascadeTarget = SCORE_THREE_ALLIANCE - 100;
  pros::delay(550);
  openClamp();
  //--------------------------------------------------------------------------------

  // drive away and turn towards matchloader
  chassis.moveToPoint(-58, -17, 1200, {.maxSpeed = 60});
  pros::delay(800);
  cascadeTarget = 0;
  chassis.turnToHeading(178, 1000);
  chassis.waitUntilDone();
  pros::delay(500);

  // THIRD MATCHLOAD SEQUENCE PIN IN BASE OF OTHER ALLIANCE
  // GOAL____________________________________________

  chassis.moveToPoint(-62.5, -3, 1500, {.forwards = false, .maxSpeed = 50});
  chassis.waitUntilDone();
  closeClamp();
  pros::delay(250);
  cascadeTarget = IDLE;

  chassis.moveToPoint(-60, -16, 1000);
  pros::delay(600);
  cascadeTarget = SCORE_ONE_ALLIANCE;
  chassis.turnToHeading(-5, 1000);
  chassis.moveToPoint(-52, -35, 1500,
                      {.forwards = false, .maxSpeed = 50, .minSpeed = 20});
  chassis.waitUntilDone();
  cascadeTarget = 0;

  // place pin and remove cup
  pros::delay(500);
  openClamp();
  cascadeTarget = IDLE;
  //--------------------------------------------------------------------------------

  // drive away from goal
  chassis.moveToPoint(-58, -17, 1200, {.maxSpeed = 60});
  pros::delay(800);
  cascadeTarget = 0;
  chassis.turnToHeading(178, 1000);
  chassis.waitUntilDone();
  pros::delay(500);

  // grab last pin
  chassis.moveToPoint(-56, -3, 1500, {.forwards = false, .maxSpeed = 50});
  chassis.waitUntilDone();
  closeClamp();
  pros::delay(250);
  cascadeTarget = IDLE;

  chassis.moveToPoint(-60, -16, 1000);

  // roller and neutral goal
  chassis.turnToHeading(-75, 800);
  chassis.moveToPoint(
      -37, -34, 1500,
      {.forwards = false, .maxSpeed = 75, .minSpeed = 20, .earlyExitRange = 3});
  chassis.moveToPose(
      -25, -62, 0, 2000,
      {.forwards = false, .lead = 0.6, .maxSpeed = 75, .minSpeed = 30});
  chassis.turnToHeading(-91, 800);
  chassis.moveToPoint(-59, -55, 1000);
  cascadeTarget = 0;
  toggleActivated = true;
  driveTo(10, 30, 2000);

  chassis.moveToPoint(-4, -74, 2500, {.forwards = false, .maxSpeed = 70});
  cascadeTarget = SCORE_ONE_ALLIANCE + 450;

  // chassis.moveToPoint(-34,-56,1000,{.forwards = false});
  // toggleActivated = false;
  // chassis.waitUntilDone();
  // chassis.turnToHeading(-176,1000);
  // chassis.moveToPoint(-34,-44,1000,{.forwards = false, .maxSpeed = 70,
  // .minSpeed = 20, .earlyExitRange = 3});
  // chassis.moveToPose(-62,-17,90,2000,{.forwards = false, .maxSpeed = 80,
  // .minSpeed = 40}); chassis.turnToHeading(-176, 800);

  // GRAB LAST MATCHLOAD

  pros::delay(1000000);

  //     /**
  //     chassis.turnToHeading(178,1000);

  //     //grab first pin
  //     chassis.moveToPoint(-63,-4,1000,{.forwards = false, .maxSpeed = 70});
  //     chassis.waitUntilDone();
  //     clamp.set_value(false);
  //     pros::delay(700);

  //     //drive away from loader
  //     chassis.moveToPoint(-60,-17,1200,{.maxSpeed = 60});
  //     cascadeTarget = IDLE;

  //     //turn to alliance goal and place pin in it
  //     chassis.turnToPoint(-52,-35,800,{.forwards = false});
  //     chassis.moveToPoint(-52,-35,1500,{.forwards = false, .maxSpeed = 70});
  //     chassis.waitUntilDone();
  //     cascadeTarget = 0;
  //     pros::delay(500);
  //     clamp.set_value(true);
  //     */
}

void LeftThreePin() {
  // SET INTIIAL POSE
  chassis.setPose(0, 0, 0);
  driverTrack = false;
  tracking = false;
  clampBase = false;
  overrideCascade = false;
  // turn toggle to color
  toggleActivated = false;
  cascadeTarget = 2000;
  pros::delay(4000);
  cascadeTarget = 0;
  //     cascadeTarget = SCORE_ONE_ALLIANCE - 350;
  //     pros::delay(750);
  //     toggleActivated = false;
  //     chassis.moveToPose(-26,-16,90,1000,{.forwards = false, .lead = 0.6,
  //     .minSpeed = 65}); // 1st red alliane pin chassis.waitUntilDone();
  //     cascadeTarget = IDLE;
  //     pros::delay(350);
  //     openClamp();
  //     pros::delay(200);

  //     //move away from goal and pick up pin
  //     chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
  //     chassis.moveToPoint(-5, -15.5, 800,{.minSpeed = 70, .earlyExitRange =
  //     2}); pros::delay(800); cascadeTarget = 0;
  //     chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
  //     //autoClamping = true;
  //     chassis.turnToPoint(-19,-35,500,{.forwards = false, .earlyExitRange =
  //     2}); chassis.moveToPose(-21,-36.7,45,1500,{.forwards = false, .lead =
  //     0.1, .maxSpeed = 45}); pros::delay(1100); closeClamp();
  //     chassis.waitUntilDone();
  //     cascadeTarget = IDLE;

  // chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
  // chassis.swingToHeading(5,DriveSide::LEFT,1000,{.direction =
  // lemlib::AngularDirection::CW_CLOCKWISE, .maxSpeed = 80}); cascadeTarget =
  // SCORE_ONE_ALLIANCE;

  // chassis.moveToPoint(-27.5,-19,650,{.forwards = false, .maxSpeed = 40});
  // chassis.waitUntilDone();
  // cascadeTarget = IDLE;
  // pros::delay(250);
  // autoClamping = false;
  // openClamp();

  // chassis.moveToPoint(-29,-29,800);
  // pros::delay(500);
  // cascadeTarget = 0;

  //     chassis.turnToPoint(-46,-17,500,{.forwards = false});
  //     //autoClamping = true;
  //     chassis.moveToPoint(-47.5,-17,1200,{.forwards = false, .maxSpeed =
  //     40}); pros::delay(950); clamp.set_value(false); cascadeTarget =
  //     SCORE_TWO_ALLIANCE;

  // chassis.turnToHeading(-92, 1000,{.direction =
  // lemlib::AngularDirection::CW_CLOCKWISE}); cascadeTarget =
  // SCORE_TWO_ALLIANCE; chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
  // chassis.moveToPoint(-26,-12,750,{.forwards = false, .maxSpeed = 65});
  // chassis.waitUntilDone();
  // cascadeTarget = SCORE_ONE_ALLIANCE;
  // pros::delay(450);
  // autoClamping = false;
  // openClamp();

  // pros::delay(500);
  // chassis.moveToPoint(-62,-16,1500,{.maxSpeed = 50});
  // pros::delay(500);
  // cascadeTarget = 0;
  // chassis.waitUntilDone();
  // chassis.turnToHeading(180, 1000);
  // /**
  // chassis.moveToPoint(-41,-14,650);
  // cascadeTarget = 0;
  // chassis.turnToHeading(205,500);
  // chassis.moveToPoint(-34,-7,500,{.forwards = false,.minSpeed = 70,
  // .earlyExitRange = 2}); chassis.moveToPoint(-34,-8,600,{.forwards = false,
  // .minSpeed = 70});
  // chassis.swingToHeading(180,DriveSide::RIGHT,800,{.maxSpeed = 1270,.minSpeed
  // = 100}); driveTo(-3,127,700); pros::delay(100); closeClamp();
  // pros::delay(200);
  // cascadeTarget = SCORE_THREE_ALLIANCE;
  // chassis.turnToHeading(-2,1000);

  // chassis.moveToPoint(-25,-4,800,{.forwards = false});
  // chassis.waitUntilDone();
  // cascadeTarget = SCORE_TWO_ALLIANCE - 500;
  // pros::delay(250);
  // openClamp();
  // */
}

void LeftSplitTwoPin() {
  // SET INTIIAL POSE
  chassis.setPose(0, 0, 0);
  // disable auto clamp
  driverTrack = false;
  tracking = false;
  clampBase = false;
  // ALLIANCE COLOR
  overrideCascade = false;
  // turn toggle to color
  toggleActivated = true;
  autoClamping = false;
  cascadeTarget = SCORE_ONE_PIN;
  pros::delay(1000);
  toggleActivated = false;
  chassis.moveToPose(
      -26, -17, 90, 1200,
      {.forwards = false, .lead = 0.6, .minSpeed = 50}); // 1st red alliane pin
  pros::delay(1200);
  cascadeTarget = IDLE;
  // cascadeTarget = 0;
  pros::delay(100);
  clamp.set_value(true);
  pros::delay(250);

  // move away from goal and pick up pin
  chassis.moveToPoint(-5, -15.5, 1000, {.minSpeed = 60, .earlyExitRange = 2});
  chassis.waitUntilDone();
  cascadeTarget = 0;
  autoClamping = false;
  chassis.turnToPoint(-19, -35, 800, {.forwards = false, .earlyExitRange = 2});
  chassis.moveToPoint(-21, -36.7, 1900, {.forwards = false, .maxSpeed = 40});
  pros::delay(1400);

  clamp.set_value(false);
  pros::delay(100);

  // drive to alliance goal and stack pin
  chassis.turnToPoint(-25, -18, 800, {.forwards = false, .earlyExitRange = 3});
  cascadeTarget = SCORE_ONE_ALLIANCE;
  chassis.moveToPoint(-25, -18, 1000, {.forwards = false, .maxSpeed = 60});
  chassis.waitUntilDone();
  cascadeTarget = IDLE;
  pros::delay(500);
  autoClamping = false;
  clamp.set_value(true);

  // drive away from goal and turn to next pin/cup
  chassis.moveToPoint(-18, -34, 1000);
  pros::delay(1000);
  cascadeTarget = 0;
  autoClamping = false;
  chassis.turnToPoint(-37, -25, 500, {.forwards = false});
  chassis.moveToPoint(-47.5, -18.5, 2500, {.forwards = false, .maxSpeed = 50});
  pros::delay(1350);
  clamp.set_value(false);
  pros::delay(250);
  cascadeTarget = SCORE_ONE_ALLIANCE;

  chassis.turnToPoint(-52, -35, 800, {.forwards = false});
  chassis.moveToPoint(-52, -36, 1000, {.forwards = false, .maxSpeed = 70});
  chassis.waitUntilDone();
  cascadeTarget = IDLE;
  pros::delay(500);
  autoClamping = false;
  clamp.set_value(true);

  chassis.moveToPoint(-60, -17, 1200, {.maxSpeed = 60});
  pros::delay(800);
  cascadeTarget = 0;
  chassis.turnToHeading(180, 1000);
}

void RightSplitTwoPin() {
  // SET INTIIAL POSE
  chassis.setPose(0, 0, 0);
  // disable auto clamp
  driverTrack = false;
  tracking = false;
  clampBase = false;
  // ALLIANCE COLOR
  desiredColor = 2; // RED
  overrideCascade = false;
  // turn toggle to color
  toggleActivated = true;
  cascadeTarget = IDLE;
  pros::delay(1000);
  chassis.moveToPose(
      26, -17, -90, 1200,
      {.forwards = false, .lead = 0.6, .minSpeed = 50}); // 1st red alliane pin
  chassis.waitUntilDone();
  cascadeTarget = 0;
  pros::delay(250);
  clamp.set_value(true);
  pros::delay(250);

  // move away from goal and pick up pin
  chassis.moveToPoint(5, -15.5, 1000, {.minSpeed = 60, .earlyExitRange = 2});
  toggleActivated = false;
  chassis.turnToPoint(19, -35, 800, {.forwards = false, .earlyExitRange = 2});
  chassis.moveToPoint(20.3, -36.7, 1500, {.forwards = false, .maxSpeed = 40});
  pros::delay(1250);
  clamp.set_value(false);
  cascadeTarget = IDLE;

  // drive to alliance goal and stack pin
  chassis.turnToPoint(25, -18, 800, {.forwards = false, .earlyExitRange = 3});
  cascadeTarget = SCORE_ONE_ALLIANCE;
  chassis.moveToPoint(25, -18, 1000, {.forwards = false, .maxSpeed = 60});
  chassis.waitUntilDone();
  cascadeTarget = IDLE;
  pros::delay(500);
  clamp.set_value(true);

  // drive away from goal and turn to next pin/cup
  chassis.moveToPoint(18, -34, 1000);
  pros::delay(1000);
  cascadeTarget = 0;
  chassis.turnToPoint(37, -25, 500, {.forwards = false});
  chassis.moveToPoint(45, -21, 2000, {.forwards = false, .maxSpeed = 50});
  pros::delay(1150);
  clamp.set_value(false);
  cascadeTarget = SCORE_ONE_ALLIANCE;

  chassis.turnToPoint(52, -35, 800, {.forwards = false});
  chassis.moveToPoint(52, -35, 1000, {.forwards = false, .maxSpeed = 70});
  chassis.waitUntilDone();
  cascadeTarget = IDLE;
  pros::delay(500);
  clamp.set_value(true);

  // drive to and turn to matchloader
  chassis.moveToPoint(50, -10, 1200, {.maxSpeed = 60});
  pros::delay(800);
  cascadeTarget = 0;
  chassis.turnToHeading(-90, 1000);
}

void RightThreePin() {
  // SET INTIIAL POSE
  chassis.setPose(0, 0, 0);
  // disable auto clamp
  driverTrack = false;
  tracking = false;
  clampBase = false;
  // ALLIANCE COLOR
  desiredColor = 1; // RED
  overrideCascade = false;
  // turn toggle to color
  toggleActivated = true;
  cascadeTarget = IDLE;
  pros::delay(1000);
  chassis.moveToPose(
      26, -17, -90, 1200,
      {.forwards = false, .lead = 0.6, .minSpeed = 50}); // 1st red alliane pin
  chassis.waitUntilDone();
  cascadeTarget = 0;
  pros::delay(250);
  clamp.set_value(true);
  pros::delay(250);

  // move away from goal and pick up pin
  chassis.moveToPoint(5, -15.5, 1000, {.minSpeed = 60, .earlyExitRange = 2});

  chassis.turnToPoint(19, -35, 800, {.forwards = false, .earlyExitRange = 2});
  chassis.moveToPoint(20.3, -36.7, 1500, {.forwards = false, .maxSpeed = 40});
  pros::delay(1250);
  clamp.set_value(false);
  cascadeTarget = IDLE;

  // drive to alliance goal and stack pin
  chassis.turnToPoint(25, -18, 800, {.forwards = false, .earlyExitRange = 3});
  cascadeTarget = SCORE_ONE_ALLIANCE;
  chassis.moveToPoint(25, -18, 1200, {.forwards = false, .maxSpeed = 60});
  chassis.waitUntilDone();
  cascadeTarget = IDLE;
  pros::delay(500);
  clamp.set_value(true);

  // drive away from goal and turn to next pin/cup
  chassis.moveToPoint(18, -34, 1000);
  pros::delay(1000);
  cascadeTarget = 0;
  chassis.turnToPoint(37, -25, 500, {.forwards = false});
  chassis.moveToPoint(45, -20, 2000, {.forwards = false, .maxSpeed = 60});
  pros::delay(1150);
  clamp.set_value(false);
  cascadeTarget = IDLE;

  // drive tp goal and score pin
  chassis.turnToPoint(30, -13, 800, {.forwards = false});
  cascadeTarget = SCORE_TWO_ALLIANCE;
  chassis.moveToPoint(30, -17, 1200, {.forwards = false, .maxSpeed = 50});
  chassis.waitUntilDone();
  cascadeTarget = SCORE_ONE_ALLIANCE;
  pros::delay(500);
  clamp.set_value(true);
}

void wallPin() {
  // SET INTIIAL POSE
  chassis.setPose(0, 0, 0);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
  // disable auto clamp
  driverTrack = false;
  tracking = false;
  clampBase = false;
  // ALLIANCE COLOR
  desiredColor = 2; // RED
  overrideCascade = false;
  // turn toggle to color

  // TURN TOGGLE AND PLACE PIN IN ALLIANCE GOAL
  toggleActivated = true;
  cascadeTarget = SCORE_ONE_ALLIANCE - 300;
  pros::delay(1000);
  toggleActivated = false;
  chassis.moveToPose(
      -26, -17, 90, 1200,
      {.forwards = false, .lead = 0.6, .minSpeed = 50}); // 1st red alliane pin
  chassis.waitUntilDone();
  cascadeTarget = 0;
  pros::delay(220);
  openClamp();
  pros::delay(250);

  // MOVE TO WALL AND GRAB PIN
  chassis.moveToPoint(-9, -15.5, 1000, {.minSpeed = 60, .earlyExitRange = 2});
  chassis.turnToPoint(-20, -6, 800, {.forwards = false});

  // slowing down to tune
  chassis.moveToPoint(-20, -5, 1000, {.forwards = false, .maxSpeed = 70});

  chassis.swingToHeading(180, DriveSide::LEFT, 1000, {.maxSpeed = 70});
  driveTo(-5, 127, 500);
  chassis.turnToHeading(180, 300);
  closeClamp();

  // DRIVE AWAY FROM WALL AND STACK CUP
  cascadeTarget = SCORE_ONE_ALLIANCE;
  chassis.turnToPoint(-9, -15.5, 1000, {.earlyExitRange = 2});
  chassis.moveToPoint(-9, -15.5, 1000, {.minSpeed = 60, .earlyExitRange = 2});
  chassis.turnToPoint(-26, -17, 800, {.forwards = false});
  chassis.moveToPoint(-26, -17, 1000, {.forwards = false, .maxSpeed = 50});
  chassis.waitUntilDone();
  cascadeTarget = IDLE;
  pros::delay(250);
  openClamp();

  // DRIVE AWAY FROM GOAL
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
  chassis.moveToPoint(-9, -15.5, 500, {.minSpeed = 70, .earlyExitRange = 3});
  cascadeTarget = 0;
  chassis.turnToPoint(-19, -35, 800, {.forwards = false, .earlyExitRange = 2});
  chassis.moveToPoint(-21.3, -36.7, 1300, {.forwards = false, .maxSpeed = 40});
  pros::delay(1100);
  closeClamp();
  chassis.waitUntilDone();
  cascadeTarget = SCORE_TWO_ALLIANCE;
  chassis.swingToPoint(-24, -22, DriveSide::LEFT, 1000,
                       {.direction = lemlib::AngularDirection::CW_CLOCKWISE});
  chassis.moveToPoint(-24, -22, 1000, {.forwards = false, .maxSpeed = 50});
  chassis.waitUntilDone();
  cascadeTarget = SCORE_ONE_ALLIANCE;
  pros::delay(250);
  openClamp();

  // DRIVE TO ALLIANCE GOAL AND STACK
  chassis.turnToPoint(-25, -18, 800,
                      {.forwards = false, .maxSpeed = 80, .earlyExitRange = 3});
  cascadeTarget = SCORE_ONE_ALLIANCE + 1000;
  chassis.moveToPoint(-25, -18, 1200, {.forwards = false, .maxSpeed = 60});
  chassis.waitUntilDone();
  cascadeTarget = IDLE;
  pros::delay(500);
  openClamp();
}