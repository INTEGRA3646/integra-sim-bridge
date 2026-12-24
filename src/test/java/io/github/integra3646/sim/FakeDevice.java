package io.github.integra3646.sim;

import java.nio.ByteBuffer;
import java.util.concurrent.atomic.AtomicInteger;

/** Records what the bridge does, without Phoenix. */
final class FakeDevice implements Device {
  private final DeviceKind kind;
  private final String name;
  private final int canId;
  final AtomicInteger stops = new AtomicInteger();
  final AtomicInteger applied = new AtomicInteger();
  volatile double[] state;
  volatile double volts;
  volatile byte model;

  FakeDevice(DeviceKind kind, String name, int canId) {
    this.kind = kind;
    this.name = name;
    this.canId = canId;
  }

  @Override
  public DeviceKind kind() {
    return kind;
  }

  @Override
  public String name() {
    return name;
  }

  @Override
  public int canId() {
    return canId;
  }

  @Override
  public void model(byte value) {
    model = value;
  }

  @Override
  public void apply(ByteBuffer in) {
    double[] values = new double[kind.stateBytes / Double.BYTES];
    for (int i = 0; i < values.length; i++) {
      values[i] = in.getDouble();
    }
    state = values;
    applied.incrementAndGet();
  }

  @Override
  public void command(ByteBuffer out) {
    if (kind == DeviceKind.TALON_FX) {
      out.putDouble(volts).put((byte) 1);
    }
  }

  @Override
  public void stop() {
    stops.incrementAndGet();
  }
}
