package io.github.integra3646.sim;

import java.nio.ByteBuffer;
import java.util.function.ToDoubleFunction;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.discrete.PWM;
import org.wpilib.hardware.hal.HALValue;
import org.wpilib.hardware.hal.SimBoolean;
import org.wpilib.hardware.hal.SimValue;
import org.wpilib.simulation.PWMSim;
import org.wpilib.simulation.SimDeviceSim;

/**
 * A servo: robot code sends it pulses, and it says nothing back. {@code pulse} gives their width
 * in microseconds, 0 while the servo gets none.
 */
record ServoDevice(String name, int canId, ToDoubleFunction<Cancel> pulse) implements Device {
  static final int HUB_CHANNELS = 6;

  static ServoDevice pwm(String name, PWM output) {
    PWMSim sim = new PWMSim(output);
    return new ServoDevice(
        name,
        output.getChannel(),
        cancel -> {
          cancel.check();
          return sim.getPulseMicrosecond();
        });
  }

  /**
   * A channel of REV's Servo Hub, read from the simulated device that REVLib gives to WPILib. That
   * way this library does not need REVLib. {@code ServoHubSim} and the getters of
   * {@code ServoChannel} cannot be used: in REVLib 2027.0.0-beta-1 the first looks for a value
   * that is not there and the second return other values than those that were set.
   */
  static ServoDevice hub(String name, CANPort bus, int canId, int channel) {
    if (channel < 0 || channel >= HUB_CHANNELS) {
      throw new IllegalArgumentException("a Servo Hub has the channels 0 to 5, not " + channel);
    }
    String hub = "Servo Hub [" + bus.value + "," + canId + "]";
    SimDeviceSim sim = new SimDeviceSim(hub);
    String prefix = "Channel " + channel + " ";
    SimValue width = sim.getValue(prefix + "Pulse Width");
    SimBoolean enabled = sim.getBoolean(prefix + "Enabled");
    SimBoolean powered = sim.getBoolean(prefix + "Powered");
    if (width == null || enabled == null || powered == null) {
      throw new IllegalStateException(
          "REVLib simulates no \"" + hub + "\"; create the ServoHub before IntegraSim.start");
    }
    return new ServoDevice(
        name,
        canId,
        cancel -> {
          cancel.check();
          return enabled.get() && powered.get() ? number(width.getValue()) : 0;
        });
  }

  private static double number(HALValue value) {
    return value.getType() == HALValue.DOUBLE ? value.getDouble() : value.getLong();
  }

  @Override
  public DeviceKind kind() {
    return DeviceKind.SERVO;
  }

  @Override
  public void apply(ByteBuffer state, Cancel cancel) {}

  @Override
  public void command(ByteBuffer out, Cancel cancel) {
    out.putDouble(pulse.applyAsDouble(cancel));
  }

  @Override
  public void stop(Cancel cancel) {}
}
