package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandGenericHID;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.commands.Autos;
import frc.robot.subsystems.DriveSubsystem;

/**
 * RobotContainer is where the robot gets "wired together" in code:
 * which subsystems exist, which controller drives them, and which auto runs.
 */
public class RobotContainer {

  private final DriveSubsystem drive = new DriveSubsystem();

  // We create only the controller type we're actually using (see Constants.OIConstants.USE_XBOX).
  private final CommandXboxController xbox =
      OIConstants.USE_XBOX ? new CommandXboxController(OIConstants.DRIVER_PORT) : null;
  private final CommandJoystick stick =
      OIConstants.USE_XBOX ? null : new CommandJoystick(OIConstants.DRIVER_PORT);

  // Whichever controller we're using, viewed as "a thing with numbered buttons".
  private final CommandGenericHID controller = OIConstants.USE_XBOX ? xbox : stick;

  public RobotContainer() {
    // The "default command" runs whenever nothing else is using the drivetrain.
    // Normally (teleop) it drives from the controller.
    // In Driver Station Test mode it keeps all motors stopped until a test button is held.
    drive.setDefaultCommand(
        Commands.either(
            drive.testIdleCommand(),
            drive.arcadeDriveCommand(this::getForward, this::getTurn),
            DriverStation::isTest));

    configureMotorTestButtons();
  }

  /**
   * Motor test mode: in Test mode, holding a button runs ONE motor by itself.
   * Stick forward/back sets its power. See Constants.OIConstants for the button list.
   */
  private void configureMotorTestButtons() {
    int offset = OIConstants.USE_XBOX
        ? OIConstants.XBOX_TEST_BUTTON_OFFSET
        : OIConstants.FLIGHT_STICK_TEST_BUTTON_OFFSET;
    for (int canId : OIConstants.TEST_MOTOR_IDS) {
      controller.button(offset + canId)
          .and(RobotModeTriggers.test()) // these buttons do nothing outside Test mode
          .whileTrue(drive.singleMotorTestCommand(canId, this::getTestPower));
    }
  }

  /** Called from Robot.testInit(). */
  public void onTestModeStart() {
    drive.enterMotorTestMode();
  }

  /** Called from Robot.testExit(). */
  public void onTestModeEnd() {
    drive.exitMotorTestMode();
  }

  /** Raw forward/back stick value, with forward positive and the deadband removed. */
  private double getStickForward() {
    double raw = OIConstants.USE_XBOX ? xbox.getLeftY() : stick.getY();
    // Joysticks report pushing FORWARD as NEGATIVE Y (a leftover from flight simulators),
    // so we flip the sign with a minus.
    return -MathUtil.applyDeadband(raw, OIConstants.DEADBAND);
  }

  /** Forward/backward for driving, -1.0 to 1.0 (forward is positive). */
  private double getForward() {
    return getStickForward() * DriveConstants.MAX_SPEED;
  }

  /** Power for the single motor being tested, capped at TEST_MAX_OUTPUT. */
  private double getTestPower() {
    return getStickForward() * OIConstants.TEST_MAX_OUTPUT;
  }

  /**
   * Turning from the controller, -1.0 to 1.0 (turning LEFT is positive).
   *
   * Joysticks report pushing RIGHT as POSITIVE X, but WPILib treats positive rotation
   * as turning LEFT (counterclockwise). Flip the sign so pushing right turns right.
   * A missing minus sign here is the "turning is inverted" bug.
   */
  private double getTurn() {
    double raw;
    if (OIConstants.USE_XBOX) {
      raw = xbox.getRightX(); // left stick = forward/back, right stick = turn ("split arcade")
    } else if (OIConstants.FLIGHT_STICK_USE_TWIST) {
      raw = stick.getTwist();
    } else {
      raw = stick.getX();
    }
    return -MathUtil.applyDeadband(raw, OIConstants.DEADBAND) * DriveConstants.MAX_TURN;
  }

  /** The command to run in autonomous. Called from Robot.autonomousInit(). */
  public Command getAutonomousCommand() {
    return Autos.driveForward(drive);
  }
}
