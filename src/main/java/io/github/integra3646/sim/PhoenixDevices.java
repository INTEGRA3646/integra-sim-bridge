package io.github.integra3646.sim;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.core.CoreCANcoder;
import com.ctre.phoenix6.hardware.core.CorePigeon2;
import com.ctre.phoenix6.hardware.core.CoreTalonFX;
import com.ctre.phoenix6.signals.BridgeOutputValue;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.Pigeon2SimState;
import com.ctre.phoenix6.sim.TalonFXSimState;
import java.nio.ByteBuffer;

/**
 * Phoenix 6 devices. Signs: the {@code Orientation} of each sim state turns the simulator's
 * mechanism direction into the device's own direction, in both ways.
 */
final class PhoenixDevices {
  private PhoenixDevices() {}

  record TalonFx(
      String name, int canId, TalonFXSimState sim, StatusSignal<BridgeOutputValue> output)
      implements Device {
    private static final double OUTPUT_HZ = 250;
    private static final double FIRST_UPDATE_S = 1;

    static final byte DRIVEN = 0;
    static final byte BRAKE = 1;
    static final byte COAST = 2;
    static final byte UNKNOWN = (byte) 255;

    TalonFx(String name, CoreTalonFX motor) {
      // A private copy of the signal: the robot program may refresh its own at the same time.
      this(name, motor.getDeviceID(), motor.getSimState(), motor.getBridgeOutput(false).clone());
    }

    @Override
    public DeviceKind kind() {
      return DeviceKind.TALON_FX;
    }

    @Override
    public void prepare() {
      // Right after its creation a simulated motor does not answer yet, and Phoenix would print an
      // error. The fixed rate also keeps the signal alive after optimizeBusUtilization.
      output.waitForUpdate(FIRST_UPDATE_S, false);
      output.setUpdateFrequency(OUTPUT_HZ);
    }

    /**
     * Phoenix works out its current limits with a motor model of its own, a Kraken X60 unless told
     * otherwise. With another motor than the simulator's, a limited motor would push instead of
     * brake.
     */
    @Override
    public void model(byte model) {
      switch (model) {
        case Protocol.KRAKEN_X60 -> sim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
        case Protocol.KRAKEN_X44 -> sim.setMotorType(TalonFXSimState.MotorType.KrakenX44);
        default -> {
          // Unknown to this library: keep what the robot code has set.
        }
      }
    }

    @Override
    public void apply(ByteBuffer state) {
      sim.setRawRotorPosition(state.getDouble());
      sim.setRotorVelocity(state.getDouble());
      sim.setSupplyVoltage(state.getDouble());
    }

    @Override
    public void command(ByteBuffer out) {
      double volts = sim.getMotorVoltage();
      out.putDouble(volts);
      // The signal is a few milliseconds old, the voltage is not.
      out.put(volts != 0 ? DRIVEN : neutral());
    }

    private byte neutral() {
      output.refresh(false);
      if (!output.getStatus().isOK()) {
        return UNKNOWN;
      }
      return switch (output.getValue()) {
        case Coast, FaultCoast -> COAST;
        case Brake, FaultBrake -> BRAKE;
        default -> DRIVEN;
      };
    }

    @Override
    public void stop() {
      sim.setRotorVelocity(0);
    }
  }

  record Cancoder(String name, int canId, CANcoderSimState sim) implements Device {
    Cancoder(String name, CoreCANcoder encoder) {
      this(name, encoder.getDeviceID(), encoder.getSimState());
    }

    @Override
    public DeviceKind kind() {
      return DeviceKind.CANCODER;
    }

    @Override
    public void apply(ByteBuffer state) {
      sim.setRawPosition(state.getDouble());
      sim.setVelocity(state.getDouble());
      sim.setSupplyVoltage(state.getDouble());
    }

    @Override
    public void stop() {
      sim.setVelocity(0);
    }
  }

  record Pigeon2(String name, int canId, Pigeon2SimState sim) implements Device {
    Pigeon2(String name, CorePigeon2 gyro) {
      this(name, gyro.getDeviceID(), gyro.getSimState());
    }

    @Override
    public DeviceKind kind() {
      return DeviceKind.PIGEON2;
    }

    @Override
    public void apply(ByteBuffer state) {
      sim.setRawYaw(state.getDouble());
      sim.setPitch(state.getDouble());
      sim.setRoll(state.getDouble());
      rates(state.getDouble(), state.getDouble(), state.getDouble());
      sim.setSupplyVoltage(state.getDouble());
    }

    private void rates(double x, double y, double z) {
      sim.setAngularVelocityXProj(x);
      sim.setAngularVelocityYProj(y);
      sim.setAngularVelocityZProj(z);
    }

    @Override
    public void stop() {
      rates(0, 0, 0);
    }
  }
}
