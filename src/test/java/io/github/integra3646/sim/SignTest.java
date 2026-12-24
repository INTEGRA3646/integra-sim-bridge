package io.github.integra3646.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.sim.ChassisReference;
import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SystemcoreSim;
import org.wpilib.system.RobotController;

/** Units and signs of docs/PROTOCOL.md, checked against the real Phoenix 6 and WPILib simulation. */
class SignTest {
  private static final Cancel GO_ON = new Cancel();
  private static final CANBus BUS = new CANBus(CANPort.CAN_S0);

  @BeforeAll
  static void enable() {
    HAL.initialize();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  /** Phoenix simulates in real time, so wait for a value instead of a fixed time. */
  private static void eventually(double expected, double tolerance, DoubleSupplier actual)
      throws InterruptedException {
    long end = System.nanoTime() + 5_000_000_000L;
    while (Math.abs(actual.getAsDouble() - expected) > tolerance && System.nanoTime() < end) {
      Thread.sleep(10);
    }
    assertEquals(expected, actual.getAsDouble(), tolerance);
  }

  private static void apply(Device device, double... values) {
    ByteBuffer state = Protocol.buffer(device.kind().stateBytes);
    for (double value : values) {
      state.putDouble(value);
    }
    device.apply(state.flip(), GO_ON);
    assertEquals(0, state.remaining());
  }

  private static ByteBuffer command(Device device) {
    ByteBuffer out = Protocol.buffer(device.kind().commandBytes);
    device.command(out, GO_ON);
    assertEquals(0, out.remaining());
    return out.flip();
  }

  private static DoubleSupplier value(StatusSignal<?> signal) {
    return () -> signal.refresh().getValueAsDouble();
  }

  private static void drive(TalonFX motor, ControlRequest request, Device device, double volts,
      byte neutral) throws InterruptedException {
    eventually(volts, 0.05, () -> {
      motor.setControl(request);
      return command(device).getDouble();
    });
    eventually(neutral, 0, () -> {
      motor.setControl(request);
      return command(device).get(Double.BYTES);
    });
  }

  private static TalonFX motor(int id, InvertedValue inverted, double ratio) {
    TalonFX motor = new TalonFX(id, BUS);
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.Inverted = inverted;
    config.Feedback.SensorToMechanismRatio = ratio;
    assertTrue(motor.getConfigurator().apply(config).isOK());
    return motor;
  }

  @Test
  void rotorValuesAreRotationsOnTheMotorSide() throws Exception {
    TalonFX motor = motor(1, InvertedValue.CounterClockwise_Positive, 6);
    Device device = new PhoenixDevices.TalonFx("m", motor);
    apply(device, 12, 30, 11.5);
    eventually(12, 0.01, value(motor.getRotorPosition()));
    eventually(2, 0.01, value(motor.getPosition())); // 12 rotor rotations through 6:1
    eventually(5, 0.05, value(motor.getVelocity()));
    eventually(11.5, 0.05, value(motor.getSupplyVoltage()));
    device.stop(GO_ON);
    eventually(0, 0.01, value(motor.getVelocity()));
    eventually(2, 0.01, value(motor.getPosition()));
  }

  @Test
  void voltageAndNeutralStateReachTheSimulator() throws Exception {
    TalonFX motor = motor(2, InvertedValue.CounterClockwise_Positive, 1);
    Device device = new PhoenixDevices.TalonFx("m", motor);
    assertTrue(device.prepare(2, GO_ON));
    apply(device, 0, 0, 12);
    drive(motor, new VoltageOut(3), device, 3, PhoenixDevices.TalonFx.DRIVEN);
    drive(motor, new CoastOut(), device, 0, PhoenixDevices.TalonFx.COAST);
    drive(motor, new StaticBrake(), device, 0, PhoenixDevices.TalonFx.BRAKE);
    motor.optimizeBusUtilization();
    drive(motor, new CoastOut(), device, 0, PhoenixDevices.TalonFx.COAST);
  }

  /**
   * A braking motor at its current limit gets a voltage a little below its back-EMF. That is lower
   * for a Kraken X44 than for an X60 at the same speed, so Phoenix has to know the motor.
   */
  @Test
  void currentLimitUsesTheMotorOfTheSimulator() throws Exception {
    TalonFX motor = new TalonFX(8, BUS);
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.CurrentLimits.StatorCurrentLimit = 40;
    assertTrue(motor.getConfigurator().apply(config).isOK());
    Device device = new PhoenixDevices.TalonFx("steer", motor);
    double speed = 80; // rotations per second
    apply(device, 0, speed, 12);
    // Free speeds and stall currents of WPILib's DCMotor.
    device.model(Protocol.KRAKEN_X60, GO_ON);
    drive(motor, new VoltageOut(-6), device, limited(speed, 5785, 476.1), 0.5);
    device.model(Protocol.KRAKEN_X44, GO_ON);
    drive(motor, new VoltageOut(-6), device, limited(speed, 7368, 329.2), 0.5);
  }

  private static double limited(double speed, double freeRpm, double stallAmps) {
    return 12 * speed / (freeRpm / 60) - 40 * 12 / stallAmps;
  }

  private static void drive(TalonFX motor, ControlRequest request, Device device, double volts,
      double tolerance) throws InterruptedException {
    eventually(volts, tolerance, () -> {
      motor.setControl(request);
      return command(device).getDouble();
    });
  }

  /** Forward in code must be forward in the simulator when mounting and inversion agree. */
  @Test
  void mirroredMotorNeedsBothTheInversionAndTheOrientation() throws Exception {
    TalonFX motor = motor(3, InvertedValue.Clockwise_Positive, 1);
    motor.getSimState().Orientation = ChassisReference.Clockwise_Positive;
    Device device = new PhoenixDevices.TalonFx("right", motor);
    apply(device, 4, 0, 12);
    eventually(4, 0.01, value(motor.getPosition()));
    drive(motor, new VoltageOut(3), device, 3, PhoenixDevices.TalonFx.DRIVEN);
  }

  /** The same motor with a forgotten inversion drives backwards, as it would on the robot. */
  @Test
  void aWrongInversionStaysVisible() throws Exception {
    TalonFX motor = motor(4, InvertedValue.CounterClockwise_Positive, 1);
    motor.getSimState().Orientation = ChassisReference.Clockwise_Positive;
    Device device = new PhoenixDevices.TalonFx("right", motor);
    apply(device, 4, 0, 12);
    eventually(-4, 0.01, value(motor.getPosition()));
    drive(motor, new VoltageOut(3), device, -3, PhoenixDevices.TalonFx.DRIVEN);
  }

  /** The rate is asked for directly, so a signal that was switched off costs no waiting. */
  @Test
  void motorsWithoutSignalsAreReadyAtOnce() {
    List<Device> devices = new ArrayList<>();
    for (int id = 40; id < 48; id++) {
      TalonFX motor = motor(id, InvertedValue.CounterClockwise_Positive, 1);
      motor.optimizeBusUtilization(0);
      devices.add(new PhoenixDevices.TalonFx("m" + id, motor));
    }
    long start = System.nanoTime();
    assertTrue(devices.stream().allMatch(device -> device.prepare(2, GO_ON)));
    double seconds = (System.nanoTime() - start) / 1e9;
    assertTrue(seconds < 1.5, seconds + " s for eight motors");
  }

  /**
   * All ways to mount and configure an encoder read 0 for a wheel that points forward. Only the
   * two in which mounting and direction agree count up for a turn to the left.
   */
  @ParameterizedTest
  @CsvSource({
    "50, CounterClockwise_Positive, CounterClockwise_Positive, 1",
    "51, CounterClockwise_Positive, Clockwise_Positive, -1",
    "52, Clockwise_Positive, CounterClockwise_Positive, -1",
    "53, Clockwise_Positive, Clockwise_Positive, 1",
  })
  void encoderReadsZeroForwardWithItsMagnetOffset(
      int id, ChassisReference mounted, SensorDirectionValue direction, double sign)
      throws Exception {
    CANcoder encoder = new CANcoder(id, BUS);
    CANcoderConfiguration config = new CANcoderConfiguration();
    config.MagnetSensor.MagnetOffset = 0.2;
    config.MagnetSensor.SensorDirection = direction;
    assertTrue(encoder.getConfigurator().apply(config).isOK());
    encoder.getSimState().Orientation = mounted;
    Device device = new PhoenixDevices.Cancoder("abs", encoder, 0.2);
    assertTrue(device.prepare(2, GO_ON));
    apply(device, 0, 0, 12);
    Thread.sleep(200); // before the first update it reads 0 too
    eventually(0, 0.002, value(encoder.getAbsolutePosition()));
    apply(device, 0.125, 1.5, 12); // an eighth of a turn, counter-clockwise from above
    eventually(sign * 0.125, 0.002, value(encoder.getAbsolutePosition()));
    eventually(sign * 1.5, 0.01, value(encoder.getVelocity()));
  }

  @Test
  void gyroUsesDegreesCounterClockwisePositive() throws Exception {
    Pigeon2 gyro = new Pigeon2(6, BUS);
    Device device = new PhoenixDevices.Pigeon2("imu", gyro);
    // Phoenix takes a jump of more than half a turn the short way round, so turn in steps.
    for (int yaw = 0; yaw <= 450; yaw += 90) {
      apply(device, yaw, 10, -20, 0, 0, 30, 12);
      eventually(yaw, 0.05, value(gyro.getYaw()));
    }
    eventually(10, 0.05, value(gyro.getPitch()));
    eventually(-20, 0.05, value(gyro.getRoll()));
    eventually(30, 0.05, value(gyro.getAngularVelocityZWorld()));
    assertEquals(90, gyro.getRotation2d().getDegrees() % 360, 0.1);
    device.stop(GO_ON);
    eventually(0, 0.01, value(gyro.getAngularVelocityZWorld()));
    eventually(450, 0.05, value(gyro.getYaw()));
  }

  /** Turning about the vertical shows which way the tilted X and Y axes of the gyro point. */
  @Test
  void tiltIsRightHanded() throws Exception {
    Pigeon2 gyro = new Pigeon2(7, BUS);
    Device device = new PhoenixDevices.Pigeon2("imu", gyro);
    apply(device, 0, 0, 0, 3, 4, 0, 12);
    eventually(3, 0.05, value(gyro.getAngularVelocityXDevice()));
    eventually(4, 0.05, value(gyro.getAngularVelocityYDevice()));
    apply(device, 0, 30, 0, 0, 0, 40, 12); // positive pitch: nose down
    eventually(-20, 0.1, value(gyro.getAngularVelocityXDevice()));
    apply(device, 0, 0, 30, 0, 0, 40, 12); // positive roll: left side up
    eventually(20, 0.1, value(gyro.getAngularVelocityYDevice()));
  }

  @Test
  void hubAndInputVoltageUseVoltsAndAmperes() {
    try (PowerDistribution pdh =
        new PowerDistribution(CANPort.CAN_S0, 1, PowerDistribution.ModuleType.REV)) {
      double[] values = new double[2 + DeviceKind.PDH_CHANNELS];
      values[0] = 11.25;
      values[1] = 99;
      values[2] = 40;
      values[2 + 23] = 1.5;
      Device device = new PdhDevice("pdh", pdh);
      apply(device, values);
      assertEquals(11.25, pdh.getVoltage());
      assertEquals(40, pdh.getCurrent(0));
      assertEquals(1.5, pdh.getCurrent(23));
      assertEquals(41.5, pdh.getTotalCurrent(), 1e-9, "WPILib adds the channels itself");
      device.stop(GO_ON);
      assertEquals(0, pdh.getTotalCurrent());
    }
    SystemcoreSim.setVInVoltage(10.5);
    assertEquals(10.5, RobotController.getBatteryVoltage());
  }

  @Test
  void versionsAreThoseAtRunTime() {
    Bridge.Versions versions = SimulationStarter.versions();
    assertEquals("2027.1-1.0-beta", versions.wpilib());
    assertEquals("27.0.0-beta-1", versions.phoenix());
  }
}
