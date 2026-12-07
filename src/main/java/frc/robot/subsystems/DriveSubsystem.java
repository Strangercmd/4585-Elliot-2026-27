package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.LimitSwitchConfig.Behavior;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;

import java.util.function.DoubleSupplier;

/**
 * The drivetrain: 4 SPARK MAX controllers, each running one brushed CIM.
 *
 *   Left gearbox:  leftLeader  + leftFollower
 *   Right gearbox: rightLeader + rightFollower
 *
 * We only ever send speeds to the two LEADERS. Each follower copies its leader.
 * That way the two motors in one gearbox can never be told different things and fight.
 */
public class DriveSubsystem extends SubsystemBase {

  // MotorType.kBrushed is REQUIRED for CIMs. kBrushless is only for NEOs.
  private final SparkMax leftLeader = new SparkMax(DriveConstants.LEFT_LEADER_ID, MotorType.kBrushed);
  private final SparkMax leftFollower = new SparkMax(DriveConstants.LEFT_FOLLOWER_ID, MotorType.kBrushed);
  private final SparkMax rightLeader = new SparkMax(DriveConstants.RIGHT_LEADER_ID, MotorType.kBrushed);
  private final SparkMax rightFollower = new SparkMax(DriveConstants.RIGHT_FOLLOWER_ID, MotorType.kBrushed);

  // DifferentialDrive turns "go forward this fast, turn this much" into left/right motor speeds.
  private final DifferentialDrive drive;

  // Smooths out sudden changes in forward speed so the robot doesn't jerk or tip.
  private final SlewRateLimiter speedLimiter = new SlewRateLimiter(DriveConstants.ACCEL_LIMIT);

  // All four controllers, in this order everywhere: left leader, left follower,
  // right leader, right follower.
  private final SparkMax[] motors = {leftLeader, leftFollower, rightLeader, rightFollower};
  private final String[] motorNames = {"Left leader", "Left follower", "Right leader", "Right follower"};

  // Settings shared by all four motors (built once in the constructor).
  private final SparkMaxConfig common = new SparkMaxConfig();

  // ---- Direction settings ----
  // These live in WPILib "Preferences": they show up on the dashboard (Elastic ->
  // Preferences), can be flipped while the robot is on, take effect immediately, and are
  // saved on the roboRIO. The values in Constants are only used the very first time.
  private static final String PREF_LEFT_INVERTED = "Drive Left Side Inverted";
  private static final String PREF_RIGHT_INVERTED = "Drive Right Side Inverted";
  private static final String PREF_LEFT_FOLLOWER_OPPOSITE = "Drive Left Follower Opposite";
  private static final String PREF_RIGHT_FOLLOWER_OPPOSITE = "Drive Right Follower Opposite";
  private static final String PREF_REVERSE_TURNING = "Drive Reverse Turning";

  private boolean leftInverted;
  private boolean rightInverted;
  private boolean leftFollowerOpposite;
  private boolean rightFollowerOpposite;
  private boolean reverseTurning;

  private boolean inTestMode = false;

  // "Motors fighting" alarm: both motors on a side at high current for half a second.
  private final Debouncer leftFightTimer = new Debouncer(0.5, DebounceType.kRising);
  private final Debouncer rightFightTimer = new Debouncer(0.5, DebounceType.kRising);
  private boolean leftWasFighting = false;
  private boolean rightWasFighting = false;

  public DriveSubsystem() {
    common
        .idleMode(IdleMode.kBrake) // stop quickly when the stick is released
        .smartCurrentLimit(DriveConstants.CURRENT_LIMIT_AMPS)
        .voltageCompensation(12.0); // same stick position = same speed, even as the battery drains

    // A drivetrain has no limit switches and no encoders, so turn off anything that could
    // block one direction. A limit switch "stuck pressed" or an old soft limit stops the
    // motor in ONE direction only.
    common.limitSwitch
        .forwardLimitSwitchTriggerBehavior(Behavior.kKeepMovingMotor)
        .reverseLimitSwitchTriggerBehavior(Behavior.kKeepMovingMotor);
    common.softLimit
        .forwardSoftLimitEnabled(false)
        .reverseSoftLimitEnabled(false);

    // Create the dashboard direction settings (only if they don't exist yet), then read them.
    Preferences.initBoolean(PREF_LEFT_INVERTED, DriveConstants.LEFT_INVERTED);
    Preferences.initBoolean(PREF_RIGHT_INVERTED, DriveConstants.RIGHT_INVERTED);
    Preferences.initBoolean(PREF_LEFT_FOLLOWER_OPPOSITE, DriveConstants.LEFT_FOLLOWER_OPPOSITE);
    Preferences.initBoolean(PREF_RIGHT_FOLLOWER_OPPOSITE, DriveConstants.RIGHT_FOLLOWER_OPPOSITE);
    Preferences.initBoolean(PREF_REVERSE_TURNING, DriveConstants.REVERSE_TURNING);
    readDirectionSettings();

    // ---- Send the settings to each controller ----
    // kResetSafeParameters: wipe old settings (leftover limit switches, soft limits,
    //   old follower setups, etc.) back to factory defaults BEFORE applying ours.
    // kPersistParameters: save the result on the SPARK MAX so it survives a power cycle.
    // configureAndCheck() also shouts in the Driver Station console if a controller
    // didn't accept its settings (wrong CAN ID, unplugged, old firmware...).
    SparkMaxConfig[] configs = buildDrivingConfigs();
    for (int i = 0; i < motors.length; i++) {
      configureAndCheck(motorNames[i], motors[i], configs[i], ResetMode.kResetSafeParameters,
          PersistMode.kPersistParameters);
    }

    // Only the leaders go into DifferentialDrive. Never call set() on a follower.
    drive = new DifferentialDrive(leftLeader::set, rightLeader::set);
  }

  /**
   * Settings for normal driving.
   *
   * Leaders: which way that side spins.
   * Followers: copy the leader. Usually both CIMs in a gearbox spin the same way, so the
   * follower copies as-is. If one motor runs backwards compared with its partner, the
   * "Follower Opposite" setting makes it copy in reverse. Getting this wrong makes the two
   * motors fight: high amps, and that side barely moves.
   * (A follower ignores its own inverted() setting; only the follow() setting counts.)
   */
  private SparkMaxConfig[] buildDrivingConfigs() {
    SparkMaxConfig leftLeaderConfig = new SparkMaxConfig();
    leftLeaderConfig.apply(common).inverted(leftInverted);

    SparkMaxConfig leftFollowerConfig = new SparkMaxConfig();
    leftFollowerConfig.apply(common).follow(leftLeader, leftFollowerOpposite);

    SparkMaxConfig rightLeaderConfig = new SparkMaxConfig();
    rightLeaderConfig.apply(common).inverted(rightInverted);

    SparkMaxConfig rightFollowerConfig = new SparkMaxConfig();
    rightFollowerConfig.apply(common).follow(rightLeader, rightFollowerOpposite);

    return new SparkMaxConfig[] {leftLeaderConfig, leftFollowerConfig, rightLeaderConfig, rightFollowerConfig};
  }

  /**
   * Settings for motor test mode: nobody follows anybody, everything coasts, and each motor
   * spins the same way it would in normal driving. So both motors on one side should turn
   * the wheels the same way. If they don't, that side's "Follower Opposite" is wrong.
   */
  private SparkMaxConfig[] buildTestConfigs() {
    boolean[] inverted = {
      leftInverted,                           // left leader
      leftInverted != leftFollowerOpposite,   // left follower
      rightInverted,                          // right leader
      rightInverted != rightFollowerOpposite  // right follower
    };
    SparkMaxConfig[] configs = new SparkMaxConfig[motors.length];
    for (int i = 0; i < motors.length; i++) {
      configs[i] = new SparkMaxConfig();
      configs[i].disableFollowerMode().idleMode(IdleMode.kCoast).inverted(inverted[i]);
    }
    return configs;
  }

  /** Reads the direction settings from Preferences. Returns true if any of them changed. */
  private boolean readDirectionSettings() {
    boolean newLeftInverted = Preferences.getBoolean(PREF_LEFT_INVERTED, DriveConstants.LEFT_INVERTED);
    boolean newRightInverted = Preferences.getBoolean(PREF_RIGHT_INVERTED, DriveConstants.RIGHT_INVERTED);
    boolean newLeftOpposite =
        Preferences.getBoolean(PREF_LEFT_FOLLOWER_OPPOSITE, DriveConstants.LEFT_FOLLOWER_OPPOSITE);
    boolean newRightOpposite =
        Preferences.getBoolean(PREF_RIGHT_FOLLOWER_OPPOSITE, DriveConstants.RIGHT_FOLLOWER_OPPOSITE);
    boolean newReverseTurning = Preferences.getBoolean(PREF_REVERSE_TURNING, DriveConstants.REVERSE_TURNING);

    boolean changed = newLeftInverted != leftInverted
        || newRightInverted != rightInverted
        || newLeftOpposite != leftFollowerOpposite
        || newRightOpposite != rightFollowerOpposite
        || newReverseTurning != reverseTurning;

    leftInverted = newLeftInverted;
    rightInverted = newRightInverted;
    leftFollowerOpposite = newLeftOpposite;
    rightFollowerOpposite = newRightOpposite;
    reverseTurning = newReverseTurning;
    return changed;
  }

  /**
   * Arcade drive: one value for forward/backward, one for turning.
   *
   * @param speed    forward is positive, -1.0 to 1.0
   * @param rotation turning LEFT (counterclockwise) is positive, -1.0 to 1.0.
   *                 This is WPILib's rule, and it's the opposite of joystick X,
   *                 which is why RobotContainer flips the sign.
   */
  public void arcadeDrive(double speed, double rotation) {
    if (reverseTurning) {
      rotation = -rotation;
    }
    drive.arcadeDrive(speedLimiter.calculate(speed), rotation);
  }

  /** Stop both sides immediately. */
  public void stop() {
    speedLimiter.reset(0);
    drive.stopMotor();
  }

  /**
   * A command that drives using whatever the two suppliers report, every 20 ms.
   * "Supplier" just means "a function we can call to get the latest value",
   * for example the current joystick position.
   */
  public Command arcadeDriveCommand(DoubleSupplier speed, DoubleSupplier rotation) {
    return run(() -> arcadeDrive(speed.getAsDouble(), rotation.getAsDouble()))
        .withName("ArcadeDrive");
  }

  /** Sends a config to one SPARK MAX and reports to the Driver Station if it failed. */
  private static void configureAndCheck(
      String name, SparkMax motor, SparkMaxConfig config, ResetMode reset, PersistMode persist) {
    REVLibError result = motor.configure(config, reset, persist);
    if (result != REVLibError.kOk) {
      DriverStation.reportError(
          name + " (CAN ID " + motor.getDeviceId() + ") did not accept its settings: " + result
              + ". Check the CAN ID, CAN wiring, and that its firmware is up to date.",
          false);
    }
  }

  @Override
  public void periodic() {
    // ---- Direction settings flipped on the dashboard? Apply them right away. ----
    // Not saved on the SPARK MAXes (that's slow); the code re-sends them at every boot.
    if (readDirectionSettings()) {
      SparkMaxConfig[] configs = inTestMode ? buildTestConfigs() : buildDrivingConfigs();
      for (int i = 0; i < motors.length; i++) {
        configureAndCheck(motorNames[i], motors[i], configs[i], ResetMode.kNoResetSafeParameters,
            PersistMode.kNoPersistParameters);
      }
      DriverStation.reportWarning("Drive direction settings changed on the dashboard and were applied.", false);
    }

    // ---- "Motors fighting" alarm ----
    boolean leftFighting = !inTestMode && leftFightTimer.calculate(isFighting(leftLeader, leftFollower));
    boolean rightFighting = !inTestMode && rightFightTimer.calculate(isFighting(rightLeader, rightFollower));
    SmartDashboard.putBoolean("Drive/LEFT MOTORS FIGHTING", leftFighting);
    SmartDashboard.putBoolean("Drive/RIGHT MOTORS FIGHTING", rightFighting);
    if (leftFighting && !leftWasFighting) {
      DriverStation.reportWarning("LEFT side motors look like they are FIGHTING (both at high current). "
          + "If the robot is on blocks, flip '" + PREF_LEFT_FOLLOWER_OPPOSITE + "' in Preferences.", false);
    }
    if (rightFighting && !rightWasFighting) {
      DriverStation.reportWarning("RIGHT side motors look like they are FIGHTING (both at high current). "
          + "If the robot is on blocks, flip '" + PREF_RIGHT_FOLLOWER_OPPOSITE + "' in Preferences.", false);
    }
    leftWasFighting = leftFighting;
    rightWasFighting = rightFighting;

    // Diagnostics for every controller, shown on the dashboard under "Drive/".
    // If a number moves but the wheel doesn't, it's a hardware/config problem, not code.
    showDiagnostics("Left Leader", leftLeader);
    showDiagnostics("Left Follower", leftFollower);
    showDiagnostics("Right Leader", rightLeader);
    showDiagnostics("Right Follower", rightFollower);
  }

  /**
   * Two motors on the same side are "fighting" if the side is being driven and BOTH draw
   * high current. (Pushing against a wall also does this, so only trust it on blocks.)
   */
  private static boolean isFighting(SparkMax leader, SparkMax follower) {
    return Math.abs(leader.getAppliedOutput()) > 0.1
        && leader.getOutputCurrent() > DriveConstants.FIGHT_AMPS
        && follower.getOutputCurrent() > DriveConstants.FIGHT_AMPS;
  }

  // =====================================================================================
  // MOTOR TEST MODE
  // Used from the Driver Station's "Test" mode to run ONE motor at a time.
  // This finds a dead motor, a motor wired backwards, or two motors fighting.
  // =====================================================================================

  /**
   * Called when Test mode starts. Every motor stops following and goes to coast,
   * so one motor can run alone without the idle motor beside it acting as a brake.
   * These settings are temporary: they are NOT saved on the SPARK MAX.
   */
  public void enterMotorTestMode() {
    inTestMode = true;
    SparkMaxConfig[] configs = buildTestConfigs();
    for (int i = 0; i < motors.length; i++) {
      configureAndCheck(motorNames[i], motors[i], configs[i], ResetMode.kNoResetSafeParameters,
          PersistMode.kNoPersistParameters);
    }
    stopAllMotors();
    SmartDashboard.putString("Drive/Test/Running", "none");
  }

  /** Called when Test mode ends. Puts the normal driving settings (followers, brake) back. */
  public void exitMotorTestMode() {
    inTestMode = false;
    stopAllMotors();
    SparkMaxConfig[] configs = buildDrivingConfigs();
    for (int i = 0; i < motors.length; i++) {
      configureAndCheck(motorNames[i], motors[i], configs[i], ResetMode.kResetSafeParameters,
          PersistMode.kPersistParameters);
    }
    SmartDashboard.putString("Drive/Test/Running", "none");
  }

  /** In Test mode with no button held: keep every motor stopped. */
  public Command testIdleCommand() {
    return run(this::stopAllMotors).withName("MotorTest: idle");
  }

  /**
   * In Test mode: run ONLY the motor with this CAN ID, at the given power.
   * Every other motor stays stopped.
   */
  public Command singleMotorTestCommand(int canId, DoubleSupplier power) {
    return run(() -> {
          for (SparkMax motor : motors) {
            motor.set(motor.getDeviceId() == canId ? power.getAsDouble() : 0.0);
          }
          // Tell DifferentialDrive's safety timer we're still in control. Otherwise it
          // stops the motors after a moment because we aren't calling arcadeDrive().
          drive.feed();
          SmartDashboard.putString("Drive/Test/Running", "ID " + canId);
        })
        .finallyDo(() -> {
          stopAllMotors();
          SmartDashboard.putString("Drive/Test/Running", "none");
        })
        .withName("MotorTest: ID " + canId);
  }

  private void stopAllMotors() {
    for (SparkMax motor : motors) {
      motor.set(0.0);
    }
    speedLimiter.reset(0);
    drive.feed();
  }

  private static void showDiagnostics(String name, SparkMax motor) {
    String key = "Drive/" + name + " (ID " + motor.getDeviceId() + ")/";
    // Output: -1.0 to 1.0. Leader and follower on the SAME side should match.
    // If they are opposite signs, they are fighting.
    SmartDashboard.putNumber(key + "Output", motor.getAppliedOutput());
    SmartDashboard.putNumber(key + "Amps", motor.getOutputCurrent());
    // Blank or 0 here means the roboRIO can't talk to a controller with this CAN ID.
    SmartDashboard.putString(key + "Firmware", motor.getFirmwareString());
    // Should both stay false on a drivetrain. true means a switch input reads "pressed".
    SmartDashboard.putBoolean(key + "Fwd Limit Pressed", motor.getForwardLimitSwitch().isPressed());
    SmartDashboard.putBoolean(key + "Rev Limit Pressed", motor.getReverseLimitSwitch().isPressed());
    SmartDashboard.putBoolean(key + "Has Fault", motor.hasActiveFault());

    // WHICH fault/warning, in words. "none" is good.
    // "Sticky" ones stay listed even after the problem goes away, so a fault that only
    // flickers for a split second still shows up here.
    SmartDashboard.putString(key + "Faults", describeFaults(motor.getFaults()));
    SmartDashboard.putString(key + "Sticky Faults", describeFaults(motor.getStickyFaults()));
    SmartDashboard.putString(key + "Warnings", describeWarnings(motor.getWarnings()));
    SmartDashboard.putString(key + "Sticky Warnings", describeWarnings(motor.getStickyWarnings()));
    // Battery voltage as this controller sees it. Should be about the same on all four.
    // Much lower on one controller means a bad power connection to it.
    SmartDashboard.putNumber(key + "Bus Volts", motor.getBusVoltage());
    // Result of the last message to this controller. "kOk" is good.
    // "kCANTimeout" or similar means the CAN wiring to it is flaky.
    SmartDashboard.putString(key + "Last CAN Result", motor.getLastError().toString());
  }

  private static String describeFaults(SparkBase.Faults f) {
    StringBuilder s = new StringBuilder();
    if (f.can) s.append("CAN ");
    if (f.motorType) s.append("MotorType ");
    if (f.sensor) s.append("Sensor ");
    if (f.temperature) s.append("Temperature ");
    if (f.gateDriver) s.append("GateDriver ");
    if (f.escEeprom) s.append("EEPROM ");
    if (f.firmware) s.append("Firmware ");
    if (f.other) s.append("Other ");
    return s.length() == 0 ? "none" : s.toString().trim();
  }

  private static String describeWarnings(SparkBase.Warnings w) {
    StringBuilder s = new StringBuilder();
    if (w.brownout) s.append("Brownout ");
    if (w.overcurrent) s.append("Overcurrent ");
    if (w.stall) s.append("Stall ");
    if (w.hasReset) s.append("HasReset ");
    if (w.sensor) s.append("Sensor ");
    if (w.escEeprom) s.append("EEPROM ");
    if (w.extEeprom) s.append("ExtEEPROM ");
    if (w.other) s.append("Other ");
    return s.length() == 0 ? "none" : s.toString().trim();
  }
}
