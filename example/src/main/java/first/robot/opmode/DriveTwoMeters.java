package first.robot.opmode;

import first.robot.Drivetrain;
import first.robot.Robot;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

/** Drives 2 m along the field's x axis and stops. */
@Autonomous(name = "Drive 2 m")
public final class DriveTwoMeters extends PeriodicOpMode {
  private static final double DISTANCE_M = 2.0;
  private static final double SPEED = 1.5; // m/s
  private static final double ACCELERATION = 2.0; // m/s²; more makes the wheels slip
  private static final double KP = 2.0; // m/s per m
  private static final double KP_TURN = 4.0; // rad/s per rad

  private final Drivetrain drivetrain;
  // Braking comes from KP, so only speeding up is limited.
  private final SlewRateLimiter speed = new SlewRateLimiter(ACCELERATION, -100, 0);
  private Pose2d start;

  public DriveTwoMeters(Robot robot) {
    drivetrain = robot.drivetrain;
  }

  @Override
  public void start() {
    start = drivetrain.pose();
    speed.reset(0);
  }

  @Override
  public void periodic() {
    Pose2d now = drivetrain.pose();
    double left = start.getX() + DISTANCE_M - now.getX();
    if (Math.abs(left) < 0.01) {
      drivetrain.stop();
      return;
    }
    drivetrain.drive(
        speed.calculate(Math.clamp(KP * left, -SPEED, SPEED)),
        KP * (start.getY() - now.getY()),
        KP_TURN * start.getRotation().minus(now.getRotation()).getRadians());
  }

  @Override
  public void end() {
    drivetrain.stop();
  }
}
