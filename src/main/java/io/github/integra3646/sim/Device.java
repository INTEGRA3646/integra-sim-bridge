package io.github.integra3646.sim;

import java.nio.ByteBuffer;

/** One simulated device: reads its block of a STATE message and writes its block of a COMMAND. */
interface Device {
  DeviceKind kind();

  String name();

  int canId();

  /**
   * Asks the device for what the bridge needs from it. Runs on the bridge thread before anything
   * else, and again after a failure.
   *
   * @return false if the device did not answer within the timeout
   */
  default boolean prepare(double timeoutSeconds) {
    return true;
  }

  /** The motor model the simulator calculates with, see docs/PROTOCOL.md. */
  default void model(byte model) {}

  /** Consumes exactly {@code kind().stateBytes} bytes. */
  void apply(ByteBuffer state);

  /** Produces exactly {@code kind().commandBytes} bytes. */
  default void command(ByteBuffer out) {}

  /** The simulator went quiet: hold the last position and report no motion. */
  void stop();
}
