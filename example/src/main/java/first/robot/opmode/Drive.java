package first.robot.opmode;

import first.robot.Drivetrain;
import first.robot.Robot;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/** Field-relative driving: left stick moves, right stick turns. */
@Teleop(name = "Drive")
public final class Drive extends PeriodicOpMode {
  private final Drivetrain drivetrain;
  private final Gamepad gamepad = new Gamepad(0);

  public Drive(Robot robot) {
    drivetrain = robot.drivetrain;
  }

  @Override
  public void periodic() {
    // Sticks are positive to the back and to the right, the field frame to the front and left.
    drivetrain.drive(
        -gamepad.getLeftY() * Drivetrain.MAX_SPEED,
        -gamepad.getLeftX() * Drivetrain.MAX_SPEED,
        -gamepad.getRightX() * Drivetrain.MAX_TURN);
  }

  @Override
  public void end() {
    drivetrain.stop();
  }
}
