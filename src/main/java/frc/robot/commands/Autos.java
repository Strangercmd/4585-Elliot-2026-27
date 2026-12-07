package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.AutoConstants;
import frc.robot.subsystems.DriveSubsystem;

/**
 * Autonomous routines.
 *
 * Without encoders or a gyro, the robot can't measure how far it has gone,
 * so these routines are timed ("drive at 40% for 2 seconds").
 * Expect some variation from battery charge and carpet; test on a real field.
 */
public final class Autos {

  /** Drive straight forward for a set time, then stop. */
  public static Command driveForward(DriveSubsystem drive) {
    return drive
        .arcadeDriveCommand(() -> AutoConstants.DRIVE_SPEED, () -> 0.0)
        .withTimeout(AutoConstants.DRIVE_SECONDS)
        .andThen(drive.runOnce(drive::stop))
        .withName("DriveForward");
  }

  private Autos() {}
}
