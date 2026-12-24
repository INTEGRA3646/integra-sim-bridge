package io.github.integra3646.sim;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.hardware.core.CoreCANcoder;
import com.ctre.phoenix6.hardware.core.CorePigeon2;
import com.ctre.phoenix6.hardware.core.CoreTalonFX;
import com.ctre.phoenix6.signals.BridgeOutputValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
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
    public boolean prepare(double timeoutSeconds, Cancel cancel) {
      // A fixed rate brings the signal back after optimizeBusUtilization and keeps it alive.
      cancel.check();
      return output.setUpdateFrequency(OUTPUT_HZ, timeoutSeconds).isOK();
    }

    /**
     * Phoenix works out its current limits with a motor model of its own, a Kraken X60 unless told
     * otherwise. With another motor than the simulator's, a limited motor would push instead of
     * brake.
     */
    @Override
    public void model(byte model, Cancel cancel) {
      cancel.check();
      switch (model) {
        case Protocol.KRAKEN_X60 -> sim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
        case Protocol.KRAKEN_X44 -> sim.setMotorType(TalonFXSimState.MotorType.KrakenX44);
        default -> {
          // Unknown to this library: keep what the robot code has set.
        }
      }
    }

    @Override
    public void apply(ByteBuffer state, Cancel cancel) {
      cancel.check();
      sim.setRawRotorPosition(state.getDouble());
      cancel.check();
      sim.setRotorVelocity(state.getDouble());
      cancel.check();
      sim.setSupplyVoltage(state.getDouble());
    }

    @Override
    public void command(ByteBuffer out, Cancel cancel) {
      cancel.check();
      double volts = sim.getMotorVoltage();
      out.putDouble(volts);
      // The signal is a few milliseconds old, the voltage is not.
      out.put(volts != 0 ? DRIVEN : neutral(cancel));
    }

    private byte neutral(Cancel cancel) {
      cancel.check();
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
    public void stop(Cancel cancel) {
      cancel.check();
      sim.setRotorVelocity(0);
    }
  }

  /** {@code magnetOffset} is null if the robot code sets the offset of the sim state itself. */
  record Cancoder(String name, CoreCANcoder encoder, CANcoderSimState sim, Double magnetOffset)
      implements Device {
    Cancoder(String name, CoreCANcoder encoder, Double magnetOffset) {
      this(name, encoder, encoder.getSimState(), magnetOffset);
    }

    @Override
    public int canId() {
      return encoder.getDeviceID();
    }

    /**
     * Phoenix subtracts {@code SensorOffset} on the mechanism side, but the encoder adds its magnet
     * offset after its own direction. If mounting and direction disagree, the signs do too.
     */
    @Override
    public boolean prepare(double timeoutSeconds, Cancel cancel) {
      if (magnetOffset == null) {
        return true;
      }
      cancel.check();
      MagnetSensorConfigs config = new MagnetSensorConfigs();
      boolean ok = encoder.getConfigurator().refresh(config, timeoutSeconds).isOK();
      boolean mirrored = sim.Orientation == ChassisReference.Clockwise_Positive;
      boolean reversed = config.SensorDirection == SensorDirectionValue.Clockwise_Positive;
      sim.SensorOffset = ok && mirrored != reversed ? -magnetOffset : magnetOffset;
      return ok;
    }

    @Override
    public DeviceKind kind() {
      return DeviceKind.CANCODER;
    }

    @Override
    public void apply(ByteBuffer state, Cancel cancel) {
      cancel.check();
      sim.setRawPosition(state.getDouble());
      cancel.check();
      sim.setVelocity(state.getDouble());
      cancel.check();
      sim.setSupplyVoltage(state.getDouble());
    }

    @Override
    public void stop(Cancel cancel) {
      cancel.check();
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
    public void apply(ByteBuffer state, Cancel cancel) {
      cancel.check();
      sim.setRawYaw(state.getDouble());
      cancel.check();
      sim.setPitch(state.getDouble());
      cancel.check();
      sim.setRoll(state.getDouble());
      rates(state.getDouble(), state.getDouble(), state.getDouble(), cancel);
      cancel.check();
      sim.setSupplyVoltage(state.getDouble());
    }

    private void rates(double x, double y, double z, Cancel cancel) {
      cancel.check();
      sim.setAngularVelocityXProj(x);
      cancel.check();
      sim.setAngularVelocityYProj(y);
      cancel.check();
      sim.setAngularVelocityZProj(z);
    }

    @Override
    public void stop(Cancel cancel) {
      rates(0, 0, 0, cancel);
    }
  }
}
