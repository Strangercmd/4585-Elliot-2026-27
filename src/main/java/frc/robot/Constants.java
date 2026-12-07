package frc.robot;

/**
 * Constants holds every "magic number" on the robot in one place.
 *
 * Rule of thumb: if you ever find yourself typing a raw number (a CAN ID, a speed,
 * a port) somewhere else in the code, it probably belongs in here instead.
 * That way, when something on the robot changes, you only edit ONE file.
 */
public final class Constants {

  /** Settings for the drivetrain (the wheels and motors). */
  public static final class DriveConstants {
    // ---- CAN IDs ----
    // Each SPARK MAX has its own ID, set in the REV Hardware Client.
    // These MUST match what is actually set on each controller, or the wrong motor will move.
    public static final int LEFT_LEADER_ID = 3;
    public static final int LEFT_FOLLOWER_ID = 4;
    public static final int RIGHT_LEADER_ID = 1;
    public static final int RIGHT_FOLLOWER_ID = 2;

    // ---- Direction ----
    // The left and right gearboxes face opposite directions, so one side has to be
    // inverted or the robot will spin in place when you ask it to drive straight.
    // If the robot drives BACKWARD when you push forward, swap these two values.
    public static final boolean LEFT_INVERTED = false;
    public static final boolean RIGHT_INVERTED = true;

    // Does a follower need to spin OPPOSITE to its leader to turn the wheels the same way?
    // Normally false: both motors in a gearbox spin the same way.
    // Set to true if motor test mode shows a follower turning the wheels the opposite way
    // from its leader (same stick direction). Otherwise the two motors fight each other.
    // Left follower (ID 4): test mode showed it running opposite to ID 3, so this is true.
    public static final boolean LEFT_FOLLOWER_OPPOSITE = true;
    public static final boolean RIGHT_FOLLOWER_OPPOSITE = false;

    // true = twisting/tilting right turns the robot left. Flip this if turning is backwards
    // but forward/back is correct.
    public static final boolean REVERSE_TURNING = false;

    // IMPORTANT: the five direction settings above are only the STARTING values.
    // They can be flipped live from the dashboard (Elastic -> Preferences -> "Drive ..."),
    // and whatever is set there is saved on the roboRIO and wins over these.
    // See the README section "Fixing directions from the dashboard".

    // If BOTH motors on one side draw more than this while driving, they are probably
    // fighting each other and the dashboard shows a "FIGHTING" alarm for that side.
    // (On blocks a healthy side draws roughly 5-15 A per motor.)
    public static final double FIGHT_AMPS = 30.0;

    // ---- Motor protection ----
    // Limits how much current each motor can draw. Helps prevent brownouts
    // (the robot rebooting mid-match) and protects the CIMs. 40-60 amps is typical for CIMs.
    public static final int CURRENT_LIMIT_AMPS = 50;

    // ---- Driving feel ----
    // Maximum output (0.0 to 1.0). Start low (around 0.5) for new drivers, then raise it.
    public static final double MAX_SPEED = 0.7;
    public static final double MAX_TURN = 0.6;

    // How fast forward/backward speed may change, in "full speed per second".
    // 3.0 means 0 to full speed takes about 1/3 of a second. Lower is smoother and
    // less likely to tip the robot; higher is snappier.
    public static final double ACCEL_LIMIT = 3.0;
  }

  /** Settings for the driver's controller. */
  public static final class OIConstants {
    // The USB port the controller shows up on in the Driver Station (USB tab).
    public static final int DRIVER_PORT = 0;

    // true = Xbox-style gamepad, false = flight stick (joystick).
    public static final boolean USE_XBOX = false;

    // Flight sticks only: true = turn by twisting the stick, false = turn by tilting left/right.
    public static final boolean FLIGHT_STICK_USE_TWIST = true;

    // Joysticks rarely sit at exactly zero. Ignore any input smaller than this so
    // the robot doesn't creep when no one is touching the controller.
    public static final double DEADBAND = 0.08;

    // ---- Motor test mode (Driver Station "Test" mode) ----
    // Hold a button to run ONE motor; push the stick forward/back to set its power.
    // Flight stick: button 7 = CAN ID 1, button 8 = ID 2, button 9 = ID 3, button 10 = ID 4.
    // Xbox:         A = ID 1, B = ID 2, X = ID 3, Y = ID 4.
    public static final int FLIGHT_STICK_TEST_BUTTON_OFFSET = 6; // button = offset + CAN ID
    public static final int XBOX_TEST_BUTTON_OFFSET = 0;
    public static final int[] TEST_MOTOR_IDS = {1, 2, 3, 4};
    // Most power a motor can get in test mode (full stick = this much).
    public static final double TEST_MAX_OUTPUT = 0.3;
  }

  /** Settings for autonomous mode. */
  public static final class AutoConstants {
    // We have no encoders or gyro, so autonomous is "drive at this speed for this long".
    // Measure on the real field and adjust.
    public static final double DRIVE_SPEED = 0.4;
    public static final double DRIVE_SECONDS = 2.0;
  }

  private Constants() {}
}
