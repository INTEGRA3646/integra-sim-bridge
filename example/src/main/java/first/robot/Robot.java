package first.robot;

import io.github.integra3646.sim.IntegraSim;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;

/** A swerve robot with a flywheel. Its OpModes are in the package below. */
public final class Robot extends OpModeRobot {
  public final Drivetrain drivetrain = new Drivetrain();
  public final Launcher launcher = new Launcher();

  public Robot() {
    // The only simulator code in this project. It does nothing on the real robot, and it ends by
    // itself when the robot program ends.
    IntegraSim.start(
        sim -> {
          drivetrain.connect(sim);
          launcher.connect(sim);
        });
  }

  @Override
  public void robotPeriodic() {
    drivetrain.update();
    Telemetry.log("pose", drivetrain.pose());
    Telemetry.log("batteryVoltage", RobotController.getBatteryVoltage());
    Telemetry.log("flywheelSpeed", launcher.speed());
    Telemetry.log("totalCurrent", drivetrain.drawnCurrent());
  }
}
