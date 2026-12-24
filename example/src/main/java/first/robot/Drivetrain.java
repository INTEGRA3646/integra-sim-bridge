package first.robot;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.sim.ChassisReference;
import io.github.integra3646.sim.IntegraSim;
import java.util.Arrays;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/** Four swerve modules, a gyro and wheel odometry. */
public final class Drivetrain {
  public static final double MAX_SPEED = 4.0; // m/s
  public static final double MAX_TURN = 6.0; // rad/s

  private static final double X = 0.25;
  private static final double Y = 0.25;

  private final CANBus bus = new CANBus(CANPort.CAN_S0);
  // The drive motors on the right side are mounted the other way around.
  private final SwerveModule fl = module(1, 11, InvertedValue.CounterClockwise_Positive);
  private final SwerveModule fr = module(3, 12, InvertedValue.Clockwise_Positive);
  private final SwerveModule bl = module(5, 13, InvertedValue.CounterClockwise_Positive);
  private final SwerveModule br = module(7, 14, InvertedValue.Clockwise_Positive);
  private final SwerveModule[] modules = {fl, fr, bl, br};
  private final Pigeon2 gyro = new Pigeon2(20, bus);
  private final PowerDistribution pdh =
      new PowerDistribution(CANPort.CAN_S0, 1, PowerDistribution.ModuleType.REV);

  private final SwerveDriveKinematics kinematics =
      new SwerveDriveKinematics(
          new Translation2d(X, Y),
          new Translation2d(X, -Y),
          new Translation2d(-X, Y),
          new Translation2d(-X, -Y));
  private final SwerveDriveOdometry odometry;

  public Drivetrain() {
    gyro.getYaw().setUpdateFrequency(250);
    odometry = new SwerveDriveOdometry(kinematics, gyro.getRotation2d(), positions());

    // The only simulator code in this project. It does nothing on the real robot, and it ends by
    // itself when the robot program ends.
    IntegraSim.start(
        sim ->
            sim.talonFX("fl_drive", fl.drive)
                .talonFX("fr_drive", fr.drive, ChassisReference.Clockwise_Positive)
                .talonFX("bl_drive", bl.drive)
                .talonFX("br_drive", br.drive, ChassisReference.Clockwise_Positive)
                .talonFX("fl_steer", fl.steer)
                .talonFX("fr_steer", fr.steer)
                .talonFX("bl_steer", bl.steer)
                .talonFX("br_steer", br.steer)
                .cancoder("fl_abs", fl.encoder)
                .cancoder("fr_abs", fr.encoder)
                .cancoder("bl_abs", bl.encoder)
                .cancoder("br_abs", br.encoder)
                .pigeon2("imu", gyro)
                .pdh("pdh", pdh));
  }

  private SwerveModule module(int driveId, int encoderId, InvertedValue driveInverted) {
    return new SwerveModule(driveId, driveId + 1, encoderId, driveInverted, bus);
  }

  /** Speeds in m/s and rad/s, seen from the field. */
  public void drive(double vx, double vy, double omega) {
    ChassisVelocities robot =
        new ChassisVelocities(vx, vy, omega).toRobotRelative(gyro.getRotation2d());
    SwerveModuleVelocity[] wanted =
        SwerveDriveKinematics.desaturateWheelVelocities(
            kinematics.toWheelVelocities(robot), MAX_SPEED);
    for (int i = 0; i < modules.length; i++) {
      modules[i].set(wanted[i]);
    }
  }

  public void stop() {
    for (SwerveModule module : modules) {
      module.stop();
    }
  }

  void update() {
    odometry.update(gyro.getRotation2d(), positions());
  }

  public Pose2d pose() {
    return odometry.getPose();
  }

  double drawnCurrent() {
    return pdh.getTotalCurrent();
  }

  private SwerveModulePosition[] positions() {
    return Arrays.stream(modules).map(SwerveModule::position).toArray(SwerveModulePosition[]::new);
  }
}
