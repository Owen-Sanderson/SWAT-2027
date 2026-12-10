#pragma once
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
#include <algorithm>
#include <ctime>
#include <atomic>

// motor groups

inline pros::MotorGroup
    rightMotors({13, 12, 11},
                pros::MotorGearset::blue); // left motor group - ports 3
                                           // (reversed), 4, 5 (reversed)
inline pros::MotorGroup leftMotors(
    {-20, -19, -8},
    pros::MotorGearset::blue); // right motor group - ports 6, 7, 9 (reversed)

// devices
inline pros::MotorGroup cascade({1, -7, -2}, pros::MotorGearset::green);
inline pros::Rotation cascadeTrack(-3);
inline pros::Motor toggle(6, pros::MotorGearset::red);
inline pros::v5::Distance dist_left(18);
inline pros::v5::Distance dist_right(16);
inline pros::v5::Distance pinTrack(9);
inline pros::ADIDigitalOut clamp('A', true);
inline pros::Optical toggleOptical(14);

// Inertial Sensor on port 10
inline pros::Imu imu(4);

// tracking wheels
// horizontal tracking wheel encoder. Rotation sensor, port 20, not reversed
inline pros::Rotation horizontalEnc(5);
// vertical tracking wheel encoder. Rotation sensor, port 11, reversed
inline pros::Rotation verticalEnc(-15);
// horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot

// (negative)
inline lemlib::TrackingWheel horizontal(&horizontalEnc,
                                        lemlib::Omniwheel::NEW_2, -1.375, 1);
// vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot
// (negative)

inline lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_2,
                                      -0.5, 1);

// drivetrain settings
inline lemlib::Drivetrain drivetrain(
    &leftMotors,                // left motor group
    &rightMotors,               // right motor group
    11,                         // 10 inch track width
    lemlib::Omniwheel::NEW_275, // using new 4" omnis
    450,                        // drivetrain rpm is 360
    2 // horizontal drift is 2. If we had traction wheels, it would have been 8
);

// odometry settings
inline lemlib::OdomSensors sensors(
    &vertical, // vertical tracking wheel 1, set to null
    nullptr,   // vertical tracking wheel 2, set to nullptr as we are using IMEs
    nullptr,   // horizontal tracking wheel 1
    nullptr,   // horizontal tracking wheel 2, set to nullptr as we don't have a
               // second one
    &imu       // inertial sensor
);

inline lemlib::ControllerSettings
    lateral_controller(8.5, // proportional gain (kP)
                       0.0, // integral gain (kI)
                       2.5, // derivative gain (kD)
                       10,  // anti windup
                       0.5, // small error range, in inches
                       0,   // small error range timeout, in milliseconds
                       0,   // large error range, in inches
                       0,   // large error range timeout, in milliseconds
                       2    // maximum acceleration (slew)
    );

// angular PID controller
inline lemlib::ControllerSettings
    angular_controller(2.4, // proportional gain (kP) // 2.05
                       0,   // integral gain (kI)
                       21,  // derivative gain (kD) // 21
                       0,   // anti windup
                       2.5, // small error range, in degrees
                       800, // small error range timeout, in milliseconds
                       0,   // large error range, in degrees
                       0,   // large error range timeout, in milliseconds
                       4    // maximum acceleration (slew)
    );

// create the chassis
inline lemlib::Chassis chassis(drivetrain,         // drivetrain settings
                               lateral_controller, // lateral PID settings
                               angular_controller, // angular PID settings
                               sensors             // odometry sensors
);

inline lemlib::PID drivePID(8,   // kP
                            0,   // kI
                            2.5, // kD
                            10,  // start integral
                            false);

inline lemlib::PID liftPID(0.8, // kP
                           0,   // kI
                           0.2, // kD
                           0,   // start integral
                           false);

const double cir = M_PI * 2.0;
inline double toInch(double input) { return (input / 36000.0) * cir; }

inline void driveTo(float target, float maxSpeed, int timeout = 3000) {
  drivePID.reset();
  int start = pros::millis();
  int settled = 0;
  while (pros::millis() - start < timeout) {
    double error = target - toInch(verticalEnc.get_position());
    if (fabs(error) < 0.5) {
      settled++;
      if (settled > 200) {
        break;
      }
    }

    double output = drivePID.update(error);
    output = std::clamp<double>(output, -maxSpeed, maxSpeed);
    leftMotors.move(output);
    rightMotors.move(output);
    pros::delay(10);
  }
  leftMotors.move(0);
  rightMotors.move(0);
}

// Intake Functions

inline void cascadeUp() { cascade.move_velocity(-1000); }

inline void cascadeDown() { cascade.move_velocity(1000); }

inline void cascadeStop() { cascade.brake(); }

inline double prevError = 0;

inline double IDLE = 500;
inline double SCORE_ONE_PIN = 1200;
inline double SCORE_ONE_ALLIANCE = 1650;
inline double SCORE_TWO_ALLIANCE = 2600;
inline double SCORE_THREE_ALLIANCE = 3300;
inline double SCORE_FOUR_ALLIANCE = 4300;

inline double cascadeTarget = 0;

inline std::atomic<bool> overrideCascade{false};  // false = PID active, true = manual

inline void cascadeControl() {
  bool wasOverridden = false;

  while (true) {                                  // task never exits
    if (!overrideCascade) {
      double pos = cascade.get_position();

      if (std::isinf(pos)) {                      // sensor/motor read error: do nothing this loop
        cascade.move(0);
      } else {
        if (wasOverridden) {
          // coming back from manual: hold the current position instead of snapping to an old target
          cascadeTarget = pos;
          liftPID.reset();                        // see note below
          wasOverridden = false;
        }

        double error = cascadeTarget - pos;
        double output = liftPID.update(error);
        output = std::clamp(output, -127.0, 127.0);
        cascade.move(output);
      }
    } else {
      wasOverridden = true;                       // your manual control code drives the motor
    }

    pros::delay(10);                              // always reached, even on a read error
  }
}

inline int start = pros::millis();
inline bool tracking = true;
inline bool clampBase = true;
inline bool driverTrack = false; // enable/disable auto clamp for driver control

inline void autoClamp() {
  uint32_t clampStart = 0;
  bool armed = true;
  bool wasTracking = true;

  while (true) {
    if (driverTrack) {
      bool pinSeen = pinTrack.get_distance() < 56;

      if (!pinSeen)
        armed = true; // pin left range, re-arm

      if (wasTracking && !tracking) // R1 just pressed
      {
        armed = false; // stay quiet until the pin leaves
        clampStart = 0;
      }

      if (!wasTracking && tracking) // R1 just released
      {
        clampBase = true; // normal state becomes open, so it stays open
      }

      if (tracking && armed && pinSeen) {
        clampBase = false; // auto clamp
      } else {
        clampStart = 0;
      }

      wasTracking = tracking;
    }
    pros::delay(10);
  }
}

//inline bool autoClamping = true;
inline bool pinClamped = false;

// inline void autonomousClamp() {
//   while (autoClamping) {
//     // std::cout << "Distance: " << pinTrack.get_distance() << std::endl;
//     pinTrack.get_confidence();
//     if (pinTrack.get_distance() < 40) {
//       clamp.set_value(false);
//       // pinClamped = true;
//     }
//     pros::delay(10);
//   }
// }

inline std::atomic<bool> autoClamping{true};

inline void autonomousClamp() {
  int closeCount = 0;

  while (true) {
    if (autoClamping) {
      int32_t d = pinTrack.get_distance();

      if (d != PROS_ERR && d < 50) {      // no confidence check
        closeCount++;
      } else {
        closeCount = 0;
      }

      if (closeCount >= 1) {
        clamp.set_value(false);
        closeCount = 0;
      }
    } else {
      closeCount = 0;
    }
    pros::delay(10);
  }
}

inline void openClamp() { clamp.set_value(true); }

inline void closeClamp() { clamp.set_value(false); }

// 0=BLUE
// 1=RED

inline int desiredColor = 2;
inline bool toggleActivated;

inline void autoToggle() {
  if (toggleActivated == true) {

    // set LED brightness
    toggleOptical.set_led_pwm(100);
    toggleOptical.get_hue();
    // Active Toggle code here
    if ((desiredColor == 0) & (toggleOptical.get_hue() > 120) &
        (toggleOptical.get_hue() <= 200)) {
      toggle.brake();
    } else if ((desiredColor == 1) & (toggleOptical.get_hue() < 40)) {
      toggle.brake();
    } else {
      toggle.move(65);
    }
  }

  if (toggleActivated == false) {
    toggle.brake();
    toggleOptical.set_led_pwm(0);
  }
}

// Auto Toggle in
// Auton-----------------------------------------------------------------

class Beam {
public:
  float angleOffset; // degrees relative to robot forward
  float xOffset;     // inches forward/back
  float yOffset;     // inches left/right
  float distance;    // inches
  pros::Distance *sensor;

  Beam(float angle, float xOff, float yOff, pros::Distance *s)
      : angleOffset(angle), xOffset(xOff), yOffset(yOff), distance(0),
        sensor(s) {}

  void update() {
    int mm = sensor->get_distance();

    // Reject invalid readings
    if (mm <= 0 || mm > 2000) {
      distance = 0;
      return;
    }

    // Convert mm → inches
    distance = mm / 25.4f;
  }
};

inline Beam left_beam(-90, 0, 0, &dist_left);
inline Beam right_beam(90, 0, 0, &dist_right); // X DONE
// inline Beam front_beam(0, 0, 0, &dist_front);   // Y DONE

inline float d_toInches(float mm) { return mm / 25.4f; }

// Converts degrees → radians
inline float d_toRadians(float deg) { return deg * M_PI / 180.0f; }

// Normalize radians to [-π, π]
inline float d_fixRadians(float rad) {
  while (rad < -M_PI)
    rad += 2 * M_PI;
  while (rad > M_PI)
    rad -= 2 * M_PI;
  return rad;
}

// Normalize radians to [0, 2π)
inline float d_reduce_radians(float rad) {
  while (rad < 0)
    rad += 2 * M_PI;
  while (rad >= 2 * M_PI)
    rad -= 2 * M_PI;
  return rad;
}

inline pros::Controller controller(pros::E_CONTROLLER_MASTER);

inline lemlib::Pose pose = chassis.getPose();
inline lemlib::Pose radPose = chassis.getPose(true);

inline void distanceResetPose(std::initializer_list<Beam *> beams) {
  float sumX = 0;
  float sumY = 0;
  int countX = 0;
  int countY = 0;
  pros::delay(5);

  // loop through all beams
  for (Beam *beamPtr : beams) {
    if (!beamPtr)
      continue; // skip null pointers

    Beam &beam = *beamPtr;

    // update beam distance (updates the actual beam object)
    beam.update();

    // skip bad readings
    float wallDistance = beam.distance;
    if (wallDistance <= 0)
      continue;

    // find global beam angle and position
    float robotAngle = d_fixRadians(radPose.theta);
    float sinRobotAngle = sinf(robotAngle);
    float cosRobotAngle = cosf(robotAngle);

    // calculate beam angle using offset
    float beamAngle = d_fixRadians(d_toRadians(pose.theta + beam.angleOffset));

    // calculate beam position using offset
    // In heading coordinate system (0=Y+, 90=X+):
    // X uses sin() for forward, cos() for right
    // Y uses cos() for forward, -sin() for right
    float beamX =
        pose.x + beam.xOffset * sinRobotAngle + beam.yOffset * cosRobotAngle;
    float beamY =
        pose.y + beam.xOffset * cosRobotAngle - beam.yOffset * sinRobotAngle;

    float sinBeamAngle = sinf(beamAngle);
    float cosBeamAngle = cosf(beamAngle);

    // calculate x and y positions of the wall based on beam distance
    // 0=Y+ means sin() goes to X and cos() goes to Y
    float wallX = beamX + wallDistance * sinBeamAngle;
    float wallY = beamY + wallDistance * cosBeamAngle;

    // Normalize angle to [0, 2π)
    float normalizedAngle = d_reduce_radians(beamAngle);

    float tolerance = d_toRadians(10);

    // Check if beam is aligned with north/south walls (North=0, South=180)
    bool pointingNorth = (normalizedAngle < tolerance) ||
                         (normalizedAngle > 2 * M_PI - tolerance);
    bool pointingSouth = (normalizedAngle > M_PI - tolerance) &&
                         (normalizedAngle < M_PI + tolerance);

    // Check if beam is aligned with east/west walls (East=90, West=270)
    bool pointingEast = (normalizedAngle > M_PI_2 - tolerance) &&
                        (normalizedAngle < M_PI_2 + tolerance);
    bool pointingWest = (normalizedAngle > 3 * M_PI_2 - tolerance) &&
                        (normalizedAngle < 3 * M_PI_2 + tolerance);

    if (pointingEast || pointingWest) {
      // Known wall position
      float knownWallX = pointingEast ? 70.5 : -70.5;

      // Calculate where the beam sensor must be
      float calcBeamX = knownWallX - wallDistance * sinBeamAngle;

      // Now calculate robot center from beam position
      // Reverse the offset transformation
      float robotX = calcBeamX - (beam.xOffset * sinRobotAngle +
                                  beam.yOffset * cosRobotAngle);

      sumX += robotX;
      countX++;
    }

    if (pointingNorth || pointingSouth) {
      // Known wall position
      float knownWallY = pointingNorth ? 70.5 : -70.5;

      // Calculate where the beam sensor must be
      float calcBeamY = knownWallY - wallDistance * cosBeamAngle;

      // Now calculate robot center from beam position
      // Reverse the offset transformation
      float robotY = calcBeamY - (beam.xOffset * cosRobotAngle -
                                  beam.yOffset * sinRobotAngle);

      sumY += robotY;
      countY++;
    }
  }

  // sets x and y based on averages of valid readings independently, keeps old
  // value if no valid readings if only x readings are valid, only x is changed
  // (same for y)

  lemlib::Pose poseXY((countX > 0) ? (sumX / countX) : pose.x,
                      (countY > 0) ? (sumY / countY) : pose.y, pose.theta);
  chassis.setPose(poseXY);
  pros::delay(10);
}