package io.github.integra3646.sim;

import java.util.concurrent.ThreadLocalRandom;
import org.wpilib.hardware.hal.SimDevice;

/**
 * A number that is different in every run of a robot program. The bridge sends it in HELLO, and
 * WPILib's WebSocket extension shows it as the value of a simulated device. A simulator that sees
 * the same number on both ways knows that it talks to one program and not to two.
 */
final class ProgramId {
  static final String DEVICE = "integra-sim-bridge";
  static final String VALUE = "program";

  private static int id;

  private ProgramId() {}

  /** Returns 0 if WPILib could not show it. Created once and kept until the process ends. */
  static synchronized int get() {
    if (id == 0) {
      int chosen = ThreadLocalRandom.current().nextInt(1, Integer.MAX_VALUE);
      SimDevice device = SimDevice.create(DEVICE);
      if (device != null) {
        if (device.createInt(VALUE, SimDevice.Direction.OUTPUT, chosen) != null) {
          id = chosen;
        } else {
          device.close();
        }
      }
    }
    return id;
  }
}
