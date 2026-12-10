#include "main.h"
#include "autons.hpp"
#include "liblvgl/llemu.hpp"
#include "subsystems.hpp"

static bool scoring = false;
static int scoreStart = 0;
static int cascadeupStart = 0;

lemlib::ExpoDriveCurve throttle_curve(0, 0, 1.025);

void opcontrol() {

  desiredColor = 2;
  autoClamping = false;
  clamp.set_value(true);
  driverTrack = true;
  overrideCascade = true;
  tracking = true;
  clampBase = true;

  while (true) {

    int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int leftX = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);

    int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

    cascade.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    // move the robot
    chassis.arcade(leftY, leftX);

    // intake controls

    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
      toggleActivated = true;
    } else {
      toggleActivated = false;
    }

    // if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1))
    // {
    //   tracking = false;
    //   clamp.set_value(!clampBase);   // opposite of the current state
    // }
    // else
    // {
    //   clamp.set_value(clampBase);    // back to the normal state
    //   tracking = true;
    // }

    static bool wasR1 = false;
    bool r1 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);

    if (r1) {
      tracking = false;
      clamp.set_value(!clampBase); // opposite of the current state
    } else {
      if (wasR1)          // R1 just released
        clampBase = true; // normal state becomes open, before we write it

      clamp.set_value(clampBase); // back to the normal state
      tracking = true;
    }

    wasR1 = r1;

    if (!scoring) {
      if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
        overrideCascade = true;
        cascade.move(-127);
      } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
        overrideCascade = true;
        cascade.move(127);
      } else if (controller.get_digital_new_press(
                     pros::E_CONTROLLER_DIGITAL_X)) {
        scoring = true;
        scoreStart = pros::millis();
        overrideCascade = true;
      } else if (overrideCascade) {
        cascade.brake();
      }
    }

    if (scoring) {
      int elapsed = pros::millis() - scoreStart;

      if (elapsed < 275) {
        // piston release
        tracking = false;
        clamp.set_value(true);
      } else if (elapsed < 500) {
        cascadeTarget = 0;
        tracking = true;
        overrideCascade = false;
        scoring = false;
      }
    }

    // delay to save resources
    pros::delay(10);
  }
}

int colorSelector;

void cycleColor() {
  colorSelector++;
  if (colorSelector > 1) {
    colorSelector = 0;
  }
}
//-----------------------------------------------------------

// auton selector
int auto_selected;

void cycleAuton() {
  auto_selected++;
  if (auto_selected >= 5) {
    auto_selected = 0;
  }
}

void autonomous() {
  if (auto_selected == 0) {
    // Left 3 Pin
    LeftThreePin();
  }
  if (auto_selected == 1) {
    // Blue Left Two Pin
    RightThreePin();
  }

  if (auto_selected == 2) {
    // Red Right 2 Pin
    LeftSplitTwoPin();
  }

  if (auto_selected == 3) {
    // Right 3 Pin
    RightSplitTwoPin();
  }

  if (auto_selected == 4) {
    // Skills
    Skills();
  }
}

// initialize function. Runs on program startup
void initialize() {
  chassis.calibrate();
  pros::lcd::initialize();
  cascade.tare_position();
  pros::Task screen_task([&]() {
    while (true) {

      // print robot location to the brain screen
      pros::lcd::print(0, "X: %f", chassis.getPose().x);         // x
      pros::lcd::print(1, "Y: %f", chassis.getPose().y);         // y
      pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
      if (colorSelector == 0) {

        pros::lcd::clear_line(4);
        pros::screen::set_pen(pros::Color::red);
        pros::lcd::print(4, "Alliance Color: Red");
        desiredColor = 1;
      } else if (colorSelector == 1) {
        pros::lcd::clear_line(4);
        pros::screen::set_pen(pros::Color::blue);
        pros::lcd::print(4, "Alliance Color: Blue");
        desiredColor = 0;
      }
      // auton selection
      if (auto_selected == 0) {
        pros::lcd::clear_line(3);
        pros::lcd::print(3, "leftFOURPin");
      }
      if (auto_selected == 1) {
        pros::lcd::clear_line(3);
        pros::lcd::print(3, "Right 3 Pin");
      }
      if (auto_selected == 2) {
        pros::lcd::clear_line(3);
        pros::lcd::print(3, "Left Split Two Pin (AWP w/ Toggle and 1 Pin)");
      }
      if (auto_selected == 3) {
        pros::lcd::clear_line(3);
        pros::lcd::print(3, "Right Split Two Pin");
      }
      if (auto_selected == 4) {
        pros::lcd::clear_line(3);
        pros::lcd::print(3, "Skills");
      }

      pros::lcd::register_btn0_cb(cycleColor);
      // pros::lcd::register_btn1_cb(cycleColor)
      pros::lcd::register_btn2_cb(cycleAuton);

      pros::delay(10);
    }
  });

  pros::Task cascadeControlTask(cascadeControl);
  pros::Task pinControlTask(autoClamp);
  pros::Task autoPinControlTask(autonomousClamp);
  pros::Task autoToggleTask(autoToggle);



}
