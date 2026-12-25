package first.robot;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import io.github.integra3646.sim.SimDevices;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.discrete.PWM;

/** A flywheel, and a flap that a servo opens. */
public final class Launcher {
  static final int CLOSED_US = 500;
  static final int OPEN_US = 900;

  final TalonFX flywheel;
  final PWM flap = new PWM(0);
  private final VelocityVoltage velocity = new VelocityVoltage(0);

  Launcher() {
    flywheel = new TalonFX(9, new CANBus(CANPort.CAN_S0));
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.CurrentLimits.StatorCurrentLimit = 80;
    config.CurrentLimits.SupplyCurrentLimit = 40;
    config.Slot0.kV = 0.124; // V per rotor rotation per second, 12 V / 97 rotations per second
    config.Slot0.kP = 0.3;
    flywheel.getConfigurator().apply(config);
  }

  /** Tells the simulator which device is which, see {@link Robot}. */
  void connect(SimDevices sim) {
    sim.talonFX("flywheel", flywheel).servo("flap", flap);
  }

  /** Rotations of the motor per second. */
  public void spin(double speed) {
    flywheel.setControl(velocity.withVelocity(speed));
  }

  public double speed() {
    return flywheel.getVelocity().getValueAsDouble();
  }

  public void open(boolean open) {
    flap.setPulseTimeMicroseconds(open ? OPEN_US : CLOSED_US);
  }

  public void stop() {
    flywheel.stopMotor();
    flap.setDisabled();
  }
}
