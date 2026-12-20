#include "main.h"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// These are out of 127
const int DRIVE_SPEED = 127;
const int TURN_SPEED = 90;
const int SWING_SPEED = 110;

///
// Constants
///
void default_constants() {
  // P, I, D, and Start I
  chassis.pid_drive_constants_set(13, 0.0, 15.5);            // Fwd/rev constants, used for odom and non odom motions
  chassis.pid_heading_constants_set(9.0, 0.0, 35.0);         // Holds the robot straight while going forward without odom
  chassis.pid_turn_constants_set(5, 1, 35);                  // Turn in place constants
  chassis.pid_swing_constants_set(6.0, 0.0, 65.0);           // Swing constants
  chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);    // Angular control for odom motions
  chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5);  // Angular control for boomerang motions

  // Exit conditions
  chassis.pid_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 500_ms);
  chassis.pid_odom_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 750_ms);
  chassis.pid_odom_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 750_ms);
  chassis.pid_turn_chain_constant_set(5_deg);
  chassis.pid_swing_chain_constant_set(5_deg);
  chassis.pid_drive_chain_constant_set(3_in);

  // Slew constants
  chassis.slew_turn_constants_set(3_deg, 70);
  chassis.slew_drive_constants_set(3_in, 70);
  chassis.slew_swing_constants_set(3_in, 80);

  // The amount that turns are prioritized over driving in odom motions
  // - if you have tracking wheels, you can run this higher.  1.0 is the max
  chassis.odom_turn_bias_set(0.9);

  chassis.odom_look_ahead_set(7_in);           // This is how far ahead in the path the robot looks at
  chassis.odom_boomerang_distance_set(16_in);  // This sets the maximum distance away from target that the carrot point can be
  chassis.odom_boomerang_dlead_set(0.625);     // This handles how aggressive the end of boomerang motions are

  chassis.pid_angle_behavior_set(ez::shortest);  // Changes the default behavior for turning, this defaults it to the shortest path there
}

void pid_tune_auto() {
  chassis.pid_drive_set(-13, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(-90, 127);
  chassis.pid_wait();

  lift::setPosition(-30, 127);

  chassis.pid_drive_set(-8, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(8, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(0, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(13, 127);
  chassis.pid_wait();
}

///
// Drive Example
///
void drive_example() {
  // The first parameter is target inches
  // The second parameter is max speed the robot will drive at
  // The third parameter is a boolean (true or false) for enabling/disabling a slew at the start of drive motions
  // for slew, only enable it when the drive distance is greater than the slew distance + a few inches

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);  // nice
  chassis.pid_wait();
}

///
// Turn Example
///
void turn_example() {
  // The first parameter is the target in degrees
  // The second parameter is max speed the robot will drive at

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Combining Turn + Drive
///
void drive_and_turn() {
  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Wait Until and Changing Max Speed
///
void wait_until_change_speed() {
  // pid_wait_until will wait until the robot gets to a desired position

  // When the robot gets to 6 inches slowly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(24_in, 30, true);
  chassis.pid_wait_until(6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // When the robot gets to -6 inches slowly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(-24_in, 30, true);
  chassis.pid_wait_until(-6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();
}

///
// Swing Example
///
void swing_example() {
  // The first parameter is ez::LEFT_SWING or ez::RIGHT_SWING
  // The second parameter is the target in degrees
  // The third parameter is the speed of the moving side of the drive
  // The fourth parameter is the speed of the still side of the drive, this allows for wider arcs

  chassis.pid_swing_set(ez::LEFT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::LEFT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();
}

///
// Motion Chaining
///
void motion_chaining() {
  // Motion chaining is where motions all try to blend together instead of individual movements.
  // This works by exiting while the robot is still moving a little bit.
  // To use this, replace pid_wait with pid_wait_quick_chain.
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // Your final motion should still be a normal pid_wait
  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Auto that tests everything
///
void combining_movements() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, -45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Interference example
///
void tug(int attempts) {
  for (int i = 0; i < attempts - 1; i++) {
    // Attempt to drive backward
    printf("i - %i", i);
    chassis.pid_drive_set(-12_in, 127);
    chassis.pid_wait();

    // If failsafed...
    if (chassis.interfered) {
      chassis.drive_sensor_reset();
      chassis.pid_drive_set(-2_in, 20);
      pros::delay(1000);
    }
    // If the robot successfully drove back, return
    else {
      return;
    }
  }
}

// If there is no interference, the robot will drive forward and turn 90 degrees.
// If interfered, the robot will drive forward and then attempt to drive backward.
void interfered_example() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  if (chassis.interfered) {
    tug(3);
    return;
  }

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Odom Drive PID
///
void odom_drive_example() {
  // This works the same as pid_drive_set, but it uses odom instead!
  // You can replace pid_drive_set with pid_odom_set and your robot will
  // have better error correction.

  chassis.pid_odom_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit
///
void odom_pure_pursuit_example() {
  // Drive to 0, 30 and pass through 6, 10 and 0, 20 on the way, with slew
  chassis.pid_odom_set({{{6_in, 10_in}, fwd, DRIVE_SPEED},
                        {{0_in, 20_in}, fwd, DRIVE_SPEED},
                        {{0_in, 30_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  // Drive to 0, 0 backwards
  chassis.pid_odom_set({{0_in, 0_in}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit Wait Until
///
void odom_pure_pursuit_wait_until_example() {
  chassis.pid_odom_set({{{0_in, 24_in}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait_until_index(1);  // Waits until the robot passes 12, 24
  // Intake.move(127);  // Set your intake to start moving once it passes through the second point in the index
  chassis.pid_wait();
  // Intake.move(0);  // Turn the intake off
}

///
// Odom Boomerang
///
void odom_boomerang_example() {
  chassis.pid_odom_set({{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Boomerang Injected Pure Pursuit
///
void odom_boomerang_injected_pure_pursuit_example() {
  chassis.pid_odom_set({{{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Calculate the offsets of your tracking wheels
///
void measure_offsets() {
  // Number of times to test
  int iterations = 10;

  // Our final offsets
  double l_offset = 0.0, r_offset = 0.0, b_offset = 0.0, f_offset = 0.0;

  // Reset all trackers if they exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->reset();
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->reset();
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->reset();
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->reset();

  for (int i = 0; i < iterations; i++) {
    // Reset pid targets and get ready for running an auton
    chassis.pid_targets_reset();
    chassis.drive_imu_reset();
    chassis.drive_sensor_reset();
    chassis.drive_brake_set(MOTOR_BRAKE_HOLD);
    chassis.odom_xyt_set(0_in, 0_in, 0_deg);
    double imu_start = chassis.odom_theta_get();
    double target = i % 2 == 0 ? 90 : 270;  // Switch the turn target every run from 270 to 90

    // Turn to target at half power
    chassis.pid_turn_set(target, 63, ez::raw);
    chassis.pid_wait();
    pros::delay(250);

    // Calculate delta in angle
    double t_delta = util::to_rad(fabs(util::wrap_angle(chassis.odom_theta_get() - imu_start)));

    // Calculate delta in sensor values that exist
    double l_delta = chassis.odom_tracker_left != nullptr ? chassis.odom_tracker_left->get() : 0.0;
    double r_delta = chassis.odom_tracker_right != nullptr ? chassis.odom_tracker_right->get() : 0.0;
    double b_delta = chassis.odom_tracker_back != nullptr ? chassis.odom_tracker_back->get() : 0.0;
    double f_delta = chassis.odom_tracker_front != nullptr ? chassis.odom_tracker_front->get() : 0.0;

    // Calculate the radius that the robot traveled
    l_offset += l_delta / t_delta;
    r_offset += r_delta / t_delta;
    b_offset += b_delta / t_delta;
    f_offset += f_delta / t_delta;
  }

  // Average all offsets
  l_offset /= iterations;
  r_offset /= iterations;
  b_offset /= iterations;
  f_offset /= iterations;

  // Set new offsets to trackers that exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->distance_to_center_set(l_offset);
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->distance_to_center_set(r_offset);
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->distance_to_center_set(b_offset);
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->distance_to_center_set(f_offset);
}

// . . .
// Make your own autonomous functions here!
// . . .

// autos that came with the library ^^^^^^^

void NewNM2p2() {
  // unlock spinner; drops preload
  toggleSpinner.move(-127);
  pros::delay(150);

  toggleSpinner.move(0);

  claw::intake();

  // turn to grab the pin cup on wall
  chassis.pid_turn_set(18, 127);
  chassis.pid_wait();

  // drive into it then clamp
  chassis.pid_drive_set(-4, 127);
  chassis.pid_wait();

  claw::toggleClamp();

  // turn away
  chassis.pid_turn_set(-26, 127);
  chassis.pid_wait();

  // drive away so we can align with the goal
  chassis.pid_drive_set(9, 127);
  chassis.pid_wait();


  
  claw::stopIntake();

  // lift for placing above preload
  lift::setPosition(-200, 127);

  // turn to face goal
  chassis.pid_turn_set(-80, 127);
  chassis.pid_wait();

  // drive into goal
  chassis.pid_drive_set(-7, 127);
  chassis.pid_wait_until(-6);

  // drop into
  lift::setPosition(-50, 127);

  pros::delay(800);

  claw::toggleClamp();

  // drive back to standing pin/cup
  chassis.pid_drive_set(8, 127);
  chassis.pid_wait();

  claw::intake();

  // turn and grab
  lift::setPosition(20, 127);
  chassis.pid_turn_set(-170, 127);
  chassis.pid_wait();

  // drive to grab
  chassis.pid_drive_set(-3.5, 127);
  chassis.pid_wait();


  // clamp/grab
  claw::toggleClamp();

  lift::setPosition(-40, 127);

  // drive back

  chassis.pid_drive_set(7, 127);
  chassis.pid_wait();

  // turn to be parallel with wall
  chassis.pid_turn_set(135, 127);
  chassis.pid_wait();

  // drive to toggle
  chassis.pid_drive_set(42, 127);
  chassis.pid_wait();

  //was at 25 js changed it to 40 to test
  // turn to toggle
  chassis.pid_turn_set(39, 100);
  chassis.pid_wait();

  // drive into toggle
  chassis.pid_drive_set(-7, 127);
  chassis.pid_wait();

  // drive/pull back
  chassis.pid_drive_set(12, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(-46,  127);
  chassis.pid_wait();

  lift::setPosition(-160, 127);
  chassis.pid_drive_set(-14, 127);
  chassis.pid_wait();

  lift::setPosition(0, 127);

  pros::delay(600);

  claw::toggleClamp();
}

void NM3WPI() {
  // unlock spinner; drops preload
  toggleSpinner.move(-127);
  pros::delay(150);

  toggleSpinner.move(0);

  claw::intake();

  // turn to grab the pin cup on wall
  chassis.pid_turn_set(-18, 127);
  chassis.pid_wait();

  // drive into it then clamp
  chassis.pid_drive_set(-4, 127);
  chassis.pid_wait();

  claw::toggleClamp();

  // turn away
  chassis.pid_turn_set(20, 127);
  chassis.pid_wait();

  // drive away so we can align with the goal
  chassis.pid_drive_set(9, 127);
  chassis.pid_wait();

  claw::stopIntake();

  // lift for placing above preload
  lift::setPosition(-200, 127);

  // turn to face goal
  chassis.pid_turn_set(76, 127);
  chassis.pid_wait();

  // drive into goal
  chassis.pid_drive_set(-7, 127);
  chassis.pid_wait_until(-6);

  // drop into
  lift::setPosition(-50, 127);

  pros::delay(800);

  claw::toggleClamp();

  // drive back to standing pin/cup
  chassis.pid_drive_set(6, 127);
  chassis.pid_wait();

  lift::setPosition(0, 127);

  // turn parallel to wall
  chassis.pid_turn_set(48, 127);
  chassis.pid_wait();

  // drive to toggle
  chassis.pid_drive_set(20, 127);
  chassis.pid_wait();

  // turn to toggle
  chassis.pid_turn_set(-50, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(-4, 127);
  chassis.pid_wait();

  // drive out of the toggle
  chassis.pid_drive_set(16, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(115, 127);
  chassis.pid_wait();

  // grab middle pin/cup

  claw::intake();


  chassis.pid_drive_set(-10, 127);
  chassis.pid_wait();
  
  pros::delay(400);

  claw::toggleClamp();

  // lift::setPosition(-80, 127);

  chassis.pid_turn_set(220, 127);
  pros::delay(800);

  claw::toggleClamp();
}

void M2p2() {
  // unlock spinner; drops preload
  toggleSpinner.move(-127);
  pros::delay(150);

  toggleSpinner.move(0);

  claw::intake();

  // turn to grab the pin cup on wall
  chassis.pid_turn_set(-18, 127);
  chassis.pid_wait();

  // drive into it then clamp
  chassis.pid_drive_set(-4, 127);
  chassis.pid_wait();

  claw::toggleClamp();

  // turn away
  chassis.pid_turn_set(20, 127);
  chassis.pid_wait();

  // drive away so we can align with the goal
  chassis.pid_drive_set(8, 127);
  chassis.pid_wait();

  claw::stopIntake();

  // lift for placing above preload
  lift::setPosition(-200, 127);

  // turn to face goal
  chassis.pid_turn_set(80, 127);
  chassis.pid_wait();

  // drive into goal
  chassis.pid_drive_set(-7, 127);
  chassis.pid_wait_quick();

  // drop into
  lift::setPosition(-50, 127);

  pros::delay(800);

  claw::toggleClamp();

  // drive back to standing pin/cup
  chassis.pid_drive_set(8, 127);
  chassis.pid_wait();

  claw::intake();

  // turn and grab
  lift::setPosition(20, 127);
  chassis.pid_turn_set(175, 127);
  chassis.pid_wait();

  // drive to grab
  chassis.pid_drive_set(-4, 127);
  chassis.pid_wait();

  // clamp/grab
  claw::toggleClamp();

  // lift to score height
  lift::setPosition(-20, 127);

  chassis.pid_turn_set(210, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(20, 127);
  chassis.pid_wait_quick();

  chassis.pid_turn_set(230, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(32, 127);
  chassis.pid_wait();

  // turn to toggle
  chassis.pid_turn_set(290, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(-6, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(6, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(65, 127);
  lift::setPosition(-240, 127);

  chassis.pid_wait();

  chassis.pid_drive_set(-8, 127);
  chassis.pid_wait_quick();

  lift::setPosition(-60, 127);

  pros::delay(400);

  claw::toggleClamp();

  chassis.pid_drive_set(6, 127);
  chassis.pid_wait();
}

void M5() {
  // unlock spinner; drops preload
  toggleSpinner.move(-127);
  pros::delay(150);

  toggleSpinner.move(0);

  claw::intake();

  // turn to grab the pin cup on wall
  chassis.pid_turn_set(-18, 127);
  chassis.pid_wait();

  // drive into it then clamp
  chassis.pid_drive_set(-4, 127);
  chassis.pid_wait();

  claw::toggleClamp();

  // turn away
  chassis.pid_turn_set(35, 127);
  chassis.pid_wait();

  // drive away so we can align with the goal
  chassis.pid_drive_set(9, 127);
  chassis.pid_wait();

  claw::stopIntake();

  // lift for placing above preload
  lift::setPosition(-200, 127);

  // turn to face goal
  chassis.pid_turn_set(80, 127);
  chassis.pid_wait();

  // drive into goal
  chassis.pid_drive_set(-9, 127);
  chassis.pid_wait_until(-6);

  // drop into
  lift::setPosition(-50, 127);

  pros::delay(800);

  claw::toggleClamp();

  // drive back to standing pin/cup
  chassis.pid_drive_set(8, 127);
  chassis.pid_wait();

  claw::intake();

  // turn and grab
  lift::setPosition(20, 127);
  chassis.pid_turn_set(175, 127);
  chassis.pid_wait();

  // drive to grab
  chassis.pid_drive_set(-4, 127);
  chassis.pid_wait();

  // clamp/grab
  claw::toggleClamp();

  // lift to score height
  lift::setPosition(-300, 127);

  // turn, drive, and place
  chassis.pid_turn_set(66, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(-10, 127);
  chassis.pid_wait();

  lift::setPosition(-210, 127);

  pros::delay(400);

  claw::toggleClamp();
  claw::stopIntake();

  pros::delay(200);

  lift::setPosition(20, 127);

  chassis.pid_drive_set(12, 127);
  chassis.pid_wait();

  // turn towards the center

  chassis.pid_turn_set(95, 127);
  chassis.pid_wait();

  // drive towards center
  chassis.pid_drive_set(-8, 127);
  chassis.pid_wait_quick_chain();

  // swing super cool towards the toggle
  chassis.pid_swing_set(ez::LEFT_SWING, 0, 100, 35);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-4, 127);
  chassis.pid_wait_quick_chain();

  // turn to the toggle
  chassis.pid_turn_set(-49, 127);
  chassis.pid_wait();

  // drive final distance
  chassis.pid_drive_set(-23, 80);
  chassis.pid_wait();

  chassis.pid_drive_set(15, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(220, 127);
  chassis.pid_wait();

   

  return;

  claw::toggleClamp();

  lift::setPosition(-270, 127);

  chassis.pid_turn_set(22, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(-45, 100);
  chassis.pid_wait();

  lift::setPosition(0, 127);

  pros::delay(200);

  claw::toggleClamp();

  pros::delay(200);

  // drive back from final goal
  chassis.pid_drive_set(4, 127);
  chassis.pid_wait_quick_chain();

  //its at -50
  // turn to toggle
  chassis.pid_turn_set(-50, 127);
  chassis.pid_wait_quick_chain();

  // final toggle switch
  chassis.pid_drive_set(-20, 127);

  chassis.pid_wait_quick();

  chassis.pid_drive_set(15, 127);
}

void solo() {
  // unlock spinner; drops preload
  toggleSpinner.move(-127);
  pros::delay(150);

  toggleSpinner.move(0);

  claw::intake();

  // turn to grab the pin cup on wall
  chassis.pid_turn_set(-18, 127);
  chassis.pid_wait();

  // drive into it then clamp
  chassis.pid_drive_set(-4, 127);
  chassis.pid_wait();

  claw::toggleClamp();

  // turn away
  chassis.pid_turn_set(20, 127);
  chassis.pid_wait();

  // drive away so we can align with the goal
  chassis.pid_drive_set(8, 127);
  chassis.pid_wait();

  claw::stopIntake();

  // lift for placing above preload
  lift::setPosition(-200, 127);

  // turn to face goal
  chassis.pid_turn_set(80, 127);
  chassis.pid_wait();

  // drive into goal
  chassis.pid_drive_set(-7, 127);
  chassis.pid_wait_quick();

  // drop into
  lift::setPosition(-50, 127);

  pros::delay(800);

  claw::toggleClamp();

  // drive back to standing pin/cup
  chassis.pid_drive_set(8, 127);
  chassis.pid_wait();

  claw::intake();

  // turn and grab
  lift::setPosition(20, 127);
  chassis.pid_turn_set(175, 127);
  chassis.pid_wait();

  // drive to grab
  chassis.pid_drive_set(-4, 127);
  chassis.pid_wait();

  // clamp/grab
  claw::toggleClamp();

  // lift to score height
  lift::setPosition(-200, 127);

  // turn for next goal
  chassis.pid_turn_set(143, 127);
  chassis.pid_wait();

  // drive to said goal
  chassis.pid_drive_set(-23, 127);
  chassis.pid_wait_quick_chain();

  // drop

  lift::setPosition(10, 127);

  pros::delay(600);

  // unclamp
  claw::toggleClamp();

  claw::stopIntake();

  // drive off
  chassis.pid_drive_set(10, 127);
  chassis.pid_wait();

  // turn to next standing pin/cup
  chassis.pid_turn_set(85, 127);
  chassis.pid_wait();

  // drive to grab it
  claw::intake();
  chassis.pid_drive_set(-15, 127);
  chassis.pid_wait_quick();

  claw::toggleClamp();

  // turn to final goal
  chassis.pid_turn_set(24, 127);
  chassis.pid_wait();

  lift::setPosition(-300, 127);

  // drive to final goal
  chassis.pid_drive_set(-48, 127);
  chassis.pid_wait_until(-38);

  lift::setPosition(-20, 127);

  // bot arrived to final goal; unclamp
  chassis.pid_wait_quick();

  pros::delay(200);

  claw::toggleClamp();

  pros::delay(200);

  // drive back from final goal
  chassis.pid_drive_set(4, 127);
  chassis.pid_wait_quick_chain();

  // turn to toggle
  chassis.pid_turn_set(-42, 127);
  chassis.pid_wait_quick_chain();

  // final toggle switch
  chassis.pid_drive_set(-20, 127);

  chassis.pid_wait_quick();

  chassis.pid_drive_set(15, 127);
}

void skillsNew() {
  M5();
  
  claw::intake();
  
  chassis.pid_turn_set(191, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(-20, 80);
  chassis.pid_wait_quick();

  claw::toggleClamp();

  pros::delay(600);

  claw::stopIntake();

  chassis.pid_turn_set(-67, 127);
  chassis.pid_wait();

  lift::setPosition(-400, 127);

  pros::delay(500);

  chassis.pid_drive_set(-12, 127);
  chassis.pid_wait();

  lift::setPosition(-300, 127);

  pros::delay(500);

  claw::toggleClamp();

  lift::setPosition(0, 127);
  
  chassis.pid_drive_set(6, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(-115, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(-45, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(-45, 127);
  chassis.pid_wait();

  claw::intake();

  for (int i = 0; i < 1; i++)
  {
    chassis.pid_drive_set(-10, 127);
    chassis.pid_wait();

    claw::toggleClamp();

    chassis.pid_drive_set(9, 127);
    chassis.pid_wait();

    chassis.pid_turn_set(45, 127);
    chassis.pid_wait();

    lift::setPosition(-500, 127);

    chassis.pid_drive_set(-26.5,50);
    chassis.pid_wait();

    pros::delay(400);

     lift::setPosition(-360, 127);

     pros::delay(400);

    claw::toggleClamp();
    claw::stopIntake();

    pros::delay(400);

    lift::setPosition(0, 127);

    chassis.pid_drive_set(15, 90);
    chassis.pid_wait();

    chassis.pid_turn_set(75, 127);
    chassis.pid_wait();

    claw::intake();
    
    chassis.pid_drive_set(-44, 127);
    chassis.pid_wait();

    // claw::toggleClamp();

    // pros::delay(600);

    // chassis.pid_drive_set(9, 127);
    // chassis.pid_wait();

    // chassis.pid_turn_set(45, 127);
    // chassis.pid_wait();

    // lift::setPosition(-800, 127);

    // chassis.pid_drive_set(-26.5,50);
    // chassis.pid_wait();

    // pros::delay(400);

    // chassis.pid_drive_set(9, 127);
    // chassis.pid_wait();

    // chassis.pid_turn_set(109, 127);
    // chassis.pid_wait();

    // lift::setPosition(-80, 127);

    // chassis.pid_drive_set(-17.5 , 127);
    // chassis.pid_wait();

    // pros::delay(400);

    // lift::setPosition(0, 127);

    // claw::stopIntake();

    // claw::toggleClamp();

    



  } 

  return;

  toggleSpinner.move(-127);
  pros::delay(150);

  toggleSpinner.move(0);

  claw::intake();

  // turn to grab the pin cup on wall
  chassis.pid_turn_set(-18, 127);
  chassis.pid_wait();

  // drive into it then clamp
  chassis.pid_drive_set(-4, 127);
  chassis.pid_wait();

  claw::toggleClamp();

  // turn away
  chassis.pid_turn_set(20, 127);
  chassis.pid_wait();

  // drive away so we can align with the goal
  chassis.pid_drive_set(10, 127);
  chassis.pid_wait();

  claw::stopIntake();

  // lift for placing above preload
  lift::setPosition(-200, 127);

  // turn to face goal
  chassis.pid_turn_set(80, 127);
  chassis.pid_wait();

  // drive into goal
  chassis.pid_drive_set(-7, 127);
  chassis.pid_wait_until(-6);

  // drop into
  lift::setPosition(-50, 127);

  pros::delay(800);

  claw::toggleClamp();

  // drive back to standing pin/cup
  chassis.pid_drive_set(8, 127);
  chassis.pid_wait();

  claw::intake();

  // turn and grab
  lift::setPosition(20, 127);
  chassis.pid_turn_set(170, 127);
  chassis.pid_wait();

  // drive to grab
  chassis.pid_drive_set(-4, 127);
  chassis.pid_wait();

  // clamp/grab
  claw::toggleClamp();

  // lift to score height
  lift::setPosition(-300, 127);

  chassis.pid_turn_set(60, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(-10, 127);
  chassis.pid_wait();

  lift::setPosition(-210, 127);

  pros::delay(400);

  claw::toggleClamp();

  pros::delay(200);

  lift::setPosition(20, 127);

  chassis.pid_drive_set(5, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(110, 127);
  chassis.pid_wait();

  return;

  // after running our m4 auto; repeatedly matchload then stack
  for (int i = 1; i < 4; i++) {
    chassis.pid_turn_set(128, 127);
    chassis.pid_wait();

    claw::intake();
    chassis.pid_drive_set(-16, 127);
    chassis.pid_wait();

    claw::toggleClamp();

    chassis.pid_drive_set(12, 127);
    chassis.pid_wait();

    chassis.pid_turn_set(215, 85);
    chassis.pid_wait();

    chassis.pid_drive_set(-28, 80 - (12 * i));

    lift::setPosition((-100 * i) - 320, 127);

    pros::delay(2000);

    chassis.pid_wait();

    lift::setPosition(-300, 127);

    pros::delay(500);

    claw::stopIntake();
    claw::toggleClamp();

    chassis.pid_drive_set(28, 127);
    lift::setPosition(0, 127);

    chassis.pid_wait();
  }

  // leave to go to parking zone

  chassis.pid_turn_set(70, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(60, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(40, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(15, 127);
  chassis.pid_wait();

  // attempt to intake a pin to stack on parking goal
  chassis.pid_turn_set(0, 127);
  chassis.pid_wait();

  intake.move(127);

  chassis.pid_drive_set(14, 70);
  chassis.pid_wait();

  pros::delay(2000);

  chassis.pid_turn_set(-15, 127);
  chassis.pid_wait();

  lift::setPosition(-120, 127);

  // try to flip with any remaining time
  chassis.pid_drive_set(-25, 127);
  chassis.pid_wait();

  flipper::set(true);
}

void skills() {
  // auto just uses the same movement from our m4 (2) auto
  M42();

  lift::setPosition(20, 127);

  // wait for the final movement to finish (moving towards the match loader wall)
  chassis.pid_wait();

  // align better with the wall
  chassis.pid_turn_set(220, 100);
  chassis.pid_wait();

  // drive into wall to align
  chassis.pid_drive_set(25, 80);
  chassis.pid_wait();

  // drive slightly off wall then turn to face the match loader
  chassis.pid_drive_set(-8, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(120, 100);
  chassis.pid_wait();

  // drive to the match loader

  for (int i = 0; i < 3; i++) {
    // drive into goal to intake a matchload
    chassis.pid_drive_set(-14, 90);
    claw::intake();
    chassis.pid_wait();

    // grab
    pros::delay(400);
    claw::toggleClamp();

    // drive back
    chassis.pid_drive_set(10, 127);
    chassis.pid_wait();
    claw::stopIntake();

    // turn to face the alliance goal
    chassis.pid_turn_set(215, 100);
    chassis.pid_wait();

    lift::setPosition(-400, 127);

    pros::delay(500);

    // drive to the alliance goal
    chassis.pid_drive_set(-30, 127);
    chassis.pid_wait();

    // lower and place
    lift::setPosition(-300, 127);
    pros::delay(300);

    claw::toggleClamp();

    pros::delay(400);

    lift::setPosition(20, 127);

    // break; intended to use a loop but we ran out of time so we ended up just matchloading then parking
    break;
  }

  chassis.pid_drive_set(10, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(90, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(60, 127);
  chassis.pid_wait();
}

void M4W() {
  // unlock spinner slightly
  toggleSpinner.move(-127);
  pros::delay(150);

  // spin the toggle
  toggleSpinner.move(127);

  // wait to be red
  pros::delay(800);

  toggleSpinner.move(0);

  pros::delay(200);

  // drive to the goal
  chassis.pid_drive_set(-10_in, 127);
  chassis.pid_wait();

  // flip
  flipper::set(true);

  pros::delay(1100);

  // unflip
  flipper::set(false);

  pros::delay(500);

  chassis.pid_drive_set(5.5, 127);
  chassis.pid_wait();

  // turn to wall
  chassis.pid_turn_set(60, 127);
  chassis.pid_wait();

  // move up a bit so we can just turn and grab the pin+cup
  chassis.pid_drive_set(-4, 127);
  chassis.pid_wait();

  claw::intake();

  // turn to grab
  chassis.pid_turn_set(90, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(-4, 100);
  chassis.pid_wait();

  claw::toggleClamp();
  lift::setPosition(-30, 127);

  pros::delay(400);

  // back out from grabbing it
  chassis.pid_drive_set(16, 127);
  chassis.pid_wait();

  lift::setPosition(-220, 127);

  chassis.pid_turn_set(40, 127);
  chassis.pid_wait();

  // drive into goal
  chassis.pid_drive_set(-9, 127);
  chassis.pid_wait();

  lift::setPosition(0, 127);

  pros::delay(300);

  claw::toggleClamp();

  chassis.pid_drive_set(8, 127);

  lift::setPosition(10, 127);

  chassis.pid_wait();

  chassis.pid_turn_set(-15, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(-18, 127);
  chassis.pid_wait_quick();

  claw::toggleClamp();

  lift::setPosition(-300, 127);

  chassis.pid_turn_set(115, 127);
  chassis.pid_wait();

  claw::stopIntake();

  chassis.pid_drive_set(-10, 127);
  chassis.pid_wait();

  lift::setPosition(-230, 127);

  pros::delay(500);

  claw::toggleClamp();

  chassis.pid_drive_set(10, 127);
  chassis.pid_wait_quick();

  lift::setPosition(10, 127);
}

void NM2plus2() {
  // unlock spinner; drops preload
  toggleSpinner.move(-127);
  pros::delay(150);

  toggleSpinner.move(0);

  claw::intake();

  // turn to grab the pin cup on wall
  chassis.pid_turn_set(-18, 127);
  chassis.pid_wait();

  // drive into it then clamp
  chassis.pid_drive_set(-4, 127);
  chassis.pid_wait();

  claw::toggleClamp();

  // turn away
  chassis.pid_turn_set(20, 127);
  chassis.pid_wait();

  // drive away so we can align with the goal
  chassis.pid_drive_set(9, 127);
  chassis.pid_wait();

  claw::stopIntake();

  // lift for placing above preload
  lift::setPosition(-200, 127);

  // turn to face goal
  chassis.pid_turn_set(80, 127);
  chassis.pid_wait();

  // drive into goal
  chassis.pid_drive_set(-7, 127);
  chassis.pid_wait_until(-6);

  // drop into
  lift::setPosition(-50, 127);

  pros::delay(800);

  claw::toggleClamp();

  // drive back to standing pin/cup
  chassis.pid_drive_set(6, 127);
  chassis.pid_wait();

  lift::setPosition(0, 127);

  // turn parallel to wall
  chassis.pid_turn_set(45, 127);
  chassis.pid_wait();

  // drive to toggle
  chassis.pid_drive_set(20, 127);
  chassis.pid_wait();

  // turn to toggle
  chassis.pid_turn_set(-45, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(-4, 127);
  chassis.pid_wait();

  // drive out of the toggle
  chassis.pid_drive_set(14, 127);
  chassis.pid_wait();

  // claw::toggleClamp();

  // turn to pin/cup
  chassis.pid_turn_set(-92, 127);
  chassis.pid_wait();

  // drive close
  chassis.pid_drive_set(-16, 127);
  chassis.pid_wait();

  claw::intake();

  // turn into and push others out of the way
  chassis.pid_turn_set(-65, 127);
  chassis.pid_wait();

  // drive to collect
  chassis.pid_drive_set(-4, 127);
  chassis.pid_wait();

  claw::toggleClamp();

  chassis.pid_turn_set(-95, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(50, 127);

  return;

  chassis.pid_drive_set(8, 127);
  chassis.pid_wait();
}

void M2plus2() {
  // unlock spinner slightly
  toggleSpinner.move(-127);
  pros::delay(150);

  // spin the toggle
  toggleSpinner.move(127);

  // wait to be red
  pros::delay(700);

  toggleSpinner.move(0);

  pros::delay(200);

  // drive to the goal
  chassis.pid_drive_set(-10_in, 127);
  chassis.pid_wait();

  // flip
  flipper::set(true);

  pros::delay(500);

  // unflip
  flipper::set(false);

  pros::delay(500);

  // drive reverse from the goal to turn and get the cup and pin
  chassis.pid_drive_set(6, 127);
  chassis.pid_wait();

  lift::setPosition(0, 127);  // lower to get first cup

  chassis.pid_turn_set(-40, 127);
  chassis.pid_wait();

  // drive slightly towards the pin/cup

  chassis.pid_drive_set(-14, 127);
  chassis.pid_wait();

  // turn to face the pin/cup
  chassis.pid_turn_set(-22, 127);
  chassis.pid_wait();

  claw::intake();

  chassis.pid_drive_set(-14, 127);
  chassis.pid_wait_until(-10);

  // grab the pin/cup
  claw::toggleClamp();
  claw::stopIntake();

  lift::setPosition(-40, 127);  // lift to get the pin/cup off the ground

  pros::delay(300);

  // turn back to goal
  chassis.pid_turn_set(200, 127);
  chassis.pid_wait();

  // drive to goal
  chassis.pid_drive_set(-38, 127);
  chassis.pid_wait_until(-8);

  // lift while driving
  lift::setPosition(-200, 127);

  chassis.pid_wait();

  // lower and place
  lift::setPosition(-30, 127);

  pros::delay(200);

  claw::toggleClamp();

  // drive off of goal
  chassis.pid_drive_set(42, 127);

  pros::delay(400);

  lift::setPosition(10, 127);

  chassis.pid_wait();

  // turn to next pin/cup
  chassis.pid_turn_set(76, 100);
  chassis.pid_wait();

  // drive while intaking with lift at ground level
  claw::intake();
  chassis.pid_drive_set(-22, 127);
  chassis.pid_wait_until(-20);

  // grab and lift
  claw::toggleClamp();

  lift::setPosition(-200, 127);

  pros::delay(400);
  claw::stopIntake();

  // turn back to goal
  chassis.pid_turn_set(205, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(-10, 127);

  // lower and place
  lift::setPosition(-0, 127);

  pros::delay(300);

  claw::toggleClamp();
}

void M42() {
  // unlock spinner slightly
  toggleSpinner.move(-127);
  pros::delay(150);

  // spin the toggle
  toggleSpinner.move(127);

  // wait to be red
  pros::delay(700);

  toggleSpinner.move(0);

  pros::delay(200);

  // drive to the goal
  chassis.pid_drive_set(-13_in, 127);
  chassis.pid_wait();

  // flip
  flipper::set(true);

  pros::delay(1100);

  // unflip
  flipper::set(false);

  pros::delay(500);

  // drive reverse from the goal to turn and get the cup and pin
  chassis.pid_drive_set(6, 127);
  chassis.pid_wait();

  lift::setPosition(0, 127);  // lower to get first cup

  chassis.pid_turn_set(-40, 127);
  chassis.pid_wait();

  // drive slightly towards the pin/cup

  chassis.pid_drive_set(-16, 127);
  chassis.pid_wait();

  // turn to face the pin/cup
  chassis.pid_turn_set(-25, 110);
  chassis.pid_wait();

  claw::intake();

  chassis.pid_drive_set(-12, 127);
  chassis.pid_wait_until(-8);

  // grab the pin/cup
  claw::toggleClamp();

  chassis.pid_wait();
  claw::stopIntake();

  lift::setPosition(-200, 127);  // lift to get the pin/cup off the ground

  pros::delay(300);

  // turn to goal
  chassis.pid_turn_set(115, 120);
  chassis.pid_wait();

  // drive to goal
  chassis.pid_drive_set(-11, 127);
  chassis.pid_wait();

  // drop and place
  lift::setPosition(-80, 127);

  pros::delay(300);

  claw::toggleClamp();

  // drive off of goal
  chassis.pid_drive_set(10, 127);
  chassis.pid_wait();

  lift::setPosition(20, 127);

  pros::delay(300);

  // turn for next pin/cup
  chassis.pid_turn_set(70, 100);
  chassis.pid_wait();

  // spin intake
  claw::intake();

  // drive to intake
  chassis.pid_drive_set(-28, 100);
  chassis.pid_wait_until(-20);

  // grab then lift
  claw::toggleClamp();

  lift::setPosition(-320, 127);

  pros::delay(300);
  claw::stopIntake();

  // turn back to goal
  chassis.pid_turn_set(210, 85);
  chassis.pid_wait();

  chassis.pid_drive_set(-12, 127);
  chassis.pid_wait_until(-8);

  // place on goal
  lift::setPosition(-130, 127);

  pros::delay(500);

  claw::toggleClamp();

  pros::delay(500);

  lift::setPosition(0, 127);

  // drive off
  chassis.pid_drive_set(27, 127);
  chassis.pid_wait();
}

// what
void fourNM() {
  chassis.pid_drive_set(-5_in, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(4_in, 127);
  chassis.pid_wait();

  toggleSpinner.move(-127);
  pros::delay(150);

  toggleSpinner.move(127);

  pros::delay(600);

  toggleSpinner.move(0);

  lift::setPosition(-250, 127);  // lift to place first pin

  chassis.pid_swing_set(LEFT_SWING, -65, 127, 5);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-5_in, 127, true);
  chassis.pid_wait();

  flipper::set(true);

  pros::delay(900);

  flipper::set(false);

  pros::delay(500);

  lift::setPosition(40, 127);  // lower to grab pin & cup

  chassis.pid_drive_set(8.5_in, 127, true);
  chassis.pid_wait();

  chassis.pid_turn_set(-25, 127);
  chassis.pid_wait();

  claw::intake();

  chassis.pid_drive_set(-26_in, 127, true);
  chassis.pid_wait();

  claw::toggleClamp();
  claw::stopIntake();

  lift::setPosition(-150, 127);

  chassis.pid_turn_set(190, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(-14, 127);
  chassis.pid_wait();

  lift::setPosition(-80, 127);

  pros::delay(500);

  claw::toggleClamp();

  chassis.pid_drive_set(16, 127);
  chassis.pid_wait_quick();

  chassis.pid_turn_set(230, 127);
  chassis.pid_wait();

  lift::setPosition(20, 127);

  claw::intake();

  chassis.pid_drive_set(-30, 127);
  chassis.pid_wait_quick();

  claw::toggleClamp();
  claw::stopIntake();

  lift::setPosition(-260, 127);

  chassis.pid_turn_set(96, 100);
  chassis.pid_wait();

  chassis.pid_drive_set(-15, 127);
  chassis.pid_wait_until(-10);

  claw::toggleClamp();
}

void N4() {
  toggleSpinner.move(-127);
  pros::delay(150);

  toggleSpinner.move(127);

  pros::delay(700);

  toggleSpinner.move(0);

  pros::delay(200);

  lift::setPosition(-250, 127);
  chassis.pid_drive_set(-13_in, 127);
  chassis.pid_wait();

  flipper::set(true);

  pros::delay(300);

  chassis.pid_drive_set(2, 127);
  chassis.pid_wait();

  flipper::set(false);

  pros::delay(300);
  lift::setPosition(0, 127);

  chassis.pid_drive_set(7, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(-40, 127);
  chassis.pid_wait_quick();

  claw::intake();

  chassis.pid_drive_set(-20, 127);

  chassis.pid_wait_until(-15);

  chassis.pid_turn_set(-18, 127);
  chassis.pid_wait_quick();

  lift::setPosition(30, 127);  // lower to get first cup

  chassis.pid_drive_set(-10, 127);
  chassis.pid_wait_until(-9);

  claw::toggleClamp();
  claw::stopIntake();

  lift::setPosition(-190, 127);

  chassis.pid_turn_set(110, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(-12, 127);
  chassis.pid_wait_until(-8);

  lift::setPosition(-80, 127);
  pros::delay(800);
  claw::toggleClamp();

  pros::delay(300);

  chassis.pid_drive_set(14, 127);
  chassis.pid_wait_quick();

  chassis.pid_turn_set(73, 127);
  chassis.pid_wait();

  lift::setPosition(30, 127);

  claw::intake();
  chassis.pid_drive_set(-38, 120);
  chassis.pid_wait_until(-28);

  claw::stopIntake();
  claw::toggleClamp();

  chassis.pid_wait_quick();

  lift::setPosition(-275, 127);

  chassis.pid_turn_set(-140, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(-14, 127);
  chassis.pid_wait_until(-12);

  lift::setPosition(-100, 127);

  pros::delay(300);

  claw::toggleClamp();

  chassis.pid_drive_set(10, 127);
}

void NM3New() {
  // unlock spinner slightly
  toggleSpinner.move(-127);
  pros::delay(150);

  // spin the toggle
  toggleSpinner.move(127);

  // wait to be red
  pros::delay(700);

  toggleSpinner.move(0);

  pros::delay(200);

  // drive to the goal
  chassis.pid_drive_set(-13_in, 127);
  chassis.pid_wait();

  // flip
  flipper::set(true);

  pros::delay(1100);

  // unflip
  flipper::set(false);

  pros::delay(500);

  // drive reverse from the goal to turn and get the cup and pin
  chassis.pid_drive_set(5.5, 127);
  chassis.pid_wait();

  // turn to wall
  chassis.pid_turn_set(-60, 127);
  chassis.pid_wait();

  // move up a bit so we can just turn and grab the pin+cup
  chassis.pid_drive_set(-4, 127);
  chassis.pid_wait();

  claw::intake();

  // turn to grab
  chassis.pid_turn_set(-90, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(-4, 100);
  chassis.pid_wait();

  claw::toggleClamp();
  lift::setPosition(-30, 127);

  pros::delay(400);

  // back out from grabbing it
  chassis.pid_drive_set(16, 127);
  chassis.pid_wait();

  lift::setPosition(-220, 127);

  chassis.pid_turn_set(-40, 127);
  chassis.pid_wait();

  // drive into goal
  chassis.pid_drive_set(-9, 127);
  chassis.pid_wait();

  lift::setPosition(0, 127);

  pros::delay(300);

  claw::toggleClamp();

  chassis.pid_drive_set(22, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(-165, 127);
  chassis.pid_wait();

  claw::toggleClamp();
  claw::intake();

  // drive into 2nd wall pin
  chassis.pid_drive_set(-18, 120);
  chassis.pid_wait();

  chassis.pid_drive_set(24, 127);
  chassis.pid_wait();

  claw::toggleClamp();

  chassis.pid_turn_set(45, 127);
  chassis.pid_wait();
}

void NM3() {
  // drive off wall to unlock wedges
  chassis.pid_drive_set(-5_in, 127);
  chassis.pid_wait();

  // drive into the wall
  chassis.pid_drive_set(5_in, 127);
  chassis.pid_wait();

  // unlock spinner
  toggleSpinner.move(-120);
  pros::delay(150);

  // spin to toggle
  toggleSpinner.move(127);

  pros::delay(450);

  toggleSpinner.move(0);

  lift::setPosition(-250, 127);  // lift to place first pin

  chassis.pid_swing_set(LEFT_SWING, -65, 127, 5);
  chassis.pid_wait_quick_chain();

  // drive into goal
  chassis.pid_drive_set(-7_in, 127, true);
  chassis.pid_wait();

  // load preload into goal
  flipper::set(true);

  pros::delay(900);

  flipper::set(false);

  pros::delay(500);

  // return;

  // lower lift for next pin/cup
  lift::setPosition(0, 127);

  // drive off of goal
  chassis.pid_drive_set(8, 127);
  chassis.pid_wait();

  // turn for wall pin & drive
  chassis.pid_turn_set(-110, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(-10, 100);
  chassis.pid_wait_quick();

  claw::intake();

  // after driving a bit turn to face
  chassis.pid_turn_set(-155, 127);
  chassis.pid_wait_until(-135);

  chassis.pid_drive_set(-3, 127);
  chassis.pid_wait();

  // grab
  claw::toggleClamp();

  // turn back to the goal
  chassis.pid_turn_set(-160, 127);
  chassis.pid_wait();

  claw::stopIntake();
  chassis.pid_drive_set(24, 127);
  chassis.pid_wait();

  // lift to place on top
  lift::setPosition(-200, 127);

  chassis.pid_turn_set(-125, 127);
  chassis.pid_wait();

  // drive over to goal
  chassis.pid_drive_set(-10, 127);
  chassis.pid_wait_until(-6);

  // lower and clamp
  lift::setPosition(-50, 127);

  pros::delay(300);

  claw::toggleClamp();

  chassis.pid_drive_set(10, 127);
}