package first.robot;

import org.wpilib.framework.OpModeRobot;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;

/** A swerve robot. Its OpModes are in the package below. */
public final class Robot extends OpModeRobot {
  public final Drivetrain drivetrain = new Drivetrain();

  @Override
  public void robotPeriodic() {
    drivetrain.update();
    Telemetry.log("pose", drivetrain.pose());
    Telemetry.log("batteryVoltage", RobotController.getBatteryVoltage());
    Telemetry.log("totalCurrent", drivetrain.drawnCurrent());
  }
}
