package io.github.integra3646.sim;

import java.nio.ByteBuffer;

/** One simulated device: reads its block of a STATE message and writes its block of a COMMAND. */
interface Device {
  DeviceKind kind();

  String name();

  int canId();

  /** Runs once on the bridge thread before anything else, so it may take a moment. */
  default void prepare() {}

  /** The motor model the simulator calculates with, see docs/PROTOCOL.md. */
  default void model(byte model) {}

  /** Consumes exactly {@code kind().stateBytes} bytes. */
  void apply(ByteBuffer state);

  /** Produces exactly {@code kind().commandBytes} bytes. */
  default void command(ByteBuffer out) {}

  /** The simulator went quiet: hold the last position and report no motion. */
  void stop();
}
