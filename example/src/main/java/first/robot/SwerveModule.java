package first.robot;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/** One swerve module: Phoenix closes the velocity and angle loops inside the motors. */
public final class SwerveModule {
  static final double WHEEL_CIRCUMFERENCE_M = 2 * Math.PI * 0.05;
  static final double DRIVE_RATIO = 6.0;
  static final double STEER_RATIO = 25.0;

  final TalonFX drive;
  final TalonFX steer;
  final CANcoder encoder;

  private final VelocityVoltage velocity = new VelocityVoltage(0);
  private final PositionVoltage angle = new PositionVoltage(0);

  SwerveModule(int driveId, int steerId, int encoderId, InvertedValue driveInverted, CANBus bus) {
    drive = new TalonFX(driveId, bus);
    steer = new TalonFX(steerId, bus);
    encoder = new CANcoder(encoderId, bus);

    TalonFXConfiguration driveConfig = new TalonFXConfiguration();
    driveConfig.MotorOutput.Inverted = driveInverted;
    driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    driveConfig.CurrentLimits.StatorCurrentLimit = 60;
    driveConfig.CurrentLimits.SupplyCurrentLimit = 40;
    driveConfig.Feedback.SensorToMechanismRatio = DRIVE_RATIO;
    driveConfig.Slot0.kV = 0.72; // V per wheel rotation per second
    driveConfig.Slot0.kP = 0.8;
    drive.getConfigurator().apply(driveConfig);

    TalonFXConfiguration steerConfig = new TalonFXConfiguration();
    steerConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    steerConfig.CurrentLimits.StatorCurrentLimit = 40;
    steerConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
    steerConfig.Feedback.FeedbackRemoteSensorID = encoderId;
    steerConfig.Feedback.RotorToSensorRatio = STEER_RATIO;
    steerConfig.ClosedLoopGeneral.ContinuousWrap = true;
    steerConfig.Slot0.kP = 60; // V per module rotation
    steerConfig.Slot0.kD = 1;
    steer.getConfigurator().apply(steerConfig);

    encoder.getPosition().setUpdateFrequency(250);
    encoder.getVelocity().setUpdateFrequency(250);
  }

  void set(SwerveModuleVelocity wanted) {
    Rotation2d now = angle();
    SwerveModuleVelocity target = wanted.optimize(now).cosineScale(now);
    drive.setControl(velocity.withVelocity(target.velocity / WHEEL_CIRCUMFERENCE_M));
    steer.setControl(angle.withPosition(target.angle.getRotations()));
  }

  void stop() {
    drive.setVoltage(0);
    steer.setVoltage(0);
  }

  SwerveModulePosition position() {
    return new SwerveModulePosition(
        drive.getPosition().getValueAsDouble() * WHEEL_CIRCUMFERENCE_M, angle());
  }

  private Rotation2d angle() {
    return Rotation2d.fromRotations(encoder.getAbsolutePosition().getValueAsDouble());
  }
}
