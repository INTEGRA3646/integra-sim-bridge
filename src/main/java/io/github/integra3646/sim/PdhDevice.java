package io.github.integra3646.sim;

import java.nio.ByteBuffer;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.simulation.PDPSim;

/** The power distribution hub, through WPILib's own simulation data. REVLib is not needed. */
record PdhDevice(String name, int canId, PDPSim sim) implements Device {
  PdhDevice(String name, PowerDistribution pdh) {
    this(name, pdh.getModule(), new PDPSim(pdh));
  }

  @Override
  public DeviceKind kind() {
    return DeviceKind.PDH;
  }

  @Override
  public void apply(ByteBuffer state) {
    sim.setVoltage(state.getDouble());
    // WPILib has no input for the total: getTotalCurrent() adds up the channels.
    state.getDouble();
    for (int channel = 0; channel < DeviceKind.PDH_CHANNELS; channel++) {
      sim.setCurrent(channel, state.getDouble());
    }
  }

  @Override
  public void stop() {
    for (int channel = 0; channel < DeviceKind.PDH_CHANNELS; channel++) {
      sim.setCurrent(channel, 0);
    }
  }
}
