package first.robot.opmode;

import first.robot.Drivetrain;
import first.robot.Launcher;
import first.robot.Robot;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * Field-relative driving: left stick moves, right stick turns. The right trigger spins the flywheel
 * up, and the flap opens as soon as that is fast enough.
 */
@Teleop(name = "Drive")
public final class Drive extends PeriodicOpMode {
  private static final double LAUNCH_SPEED = 60; // rotations per second

  private final Drivetrain drivetrain;
  private final Launcher launcher;
  private final Gamepad gamepad = new Gamepad(0);

  public Drive(Robot robot) {
    drivetrain = robot.drivetrain;
    launcher = robot.launcher;
  }

  @Override
  public void periodic() {
    // Sticks are positive to the back and to the right, the field frame to the front and left.
    drivetrain.drive(
        -gamepad.getLeftY() * Drivetrain.MAX_SPEED,
        -gamepad.getLeftX() * Drivetrain.MAX_SPEED,
        -gamepad.getRightX() * Drivetrain.MAX_TURN);
    if (gamepad.getRightTrigger() > 0.5) {
      launcher.spin(LAUNCH_SPEED);
      launcher.open(launcher.speed() > 0.95 * LAUNCH_SPEED);
    } else {
      launcher.stop();
    }
  }

  @Override
  public void end() {
    drivetrain.stop();
    launcher.stop();
  }
}
