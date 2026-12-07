package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * Robot is the entry point WPILib calls. In command-based code it stays tiny:
 * it just runs the CommandScheduler and starts/stops autonomous.
 * All the real setup lives in RobotContainer.
 */
public class Robot extends TimedRobot {
  private final RobotContainer robotContainer;
  private Command autonomousCommand;

  public Robot() {
    robotContainer = new RobotContainer();
  }

  /** Runs every 20 ms no matter what mode the robot is in. */
  @Override
  public void robotPeriodic() {
    // The scheduler is what actually runs commands and calls each subsystem's periodic().
    CommandScheduler.getInstance().run();
  }

  @Override
  public void autonomousInit() {
    autonomousCommand = robotContainer.getAutonomousCommand();
    if (autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(autonomousCommand);
    }
  }

  @Override
  public void teleopInit() {
    // Stop autonomous when teleop starts so the driver gets control right away.
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
    }
  }

  /** Test mode = motor test mode. See RobotContainer.configureMotorTestButtons(). */
  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
    robotContainer.onTestModeStart();
  }

  @Override
  public void testExit() {
    // Cancel everything so the drivetrain's default command restarts in "normal driving" form.
    CommandScheduler.getInstance().cancelAll();
    robotContainer.onTestModeEnd();
  }
}
