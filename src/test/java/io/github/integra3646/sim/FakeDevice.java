package io.github.integra3646.sim;

import java.nio.ByteBuffer;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.locks.LockSupport;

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
  volatile CountDownLatch pause;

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
  public void model(byte value, Cancel cancel) {
    model = value;
  }

  @Override
  public void apply(ByteBuffer in, Cancel cancel) {
    double[] values = new double[kind.stateBytes / Double.BYTES];
    for (int i = 0; i < values.length; i++) {
      values[i] = in.getDouble();
    }
    state = values;
    cancel.check();
    applied.incrementAndGet();
    CountDownLatch wait = pause;
    while (wait != null && wait.getCount() > 0) {
      LockSupport.parkNanos(1_000_000); // like native code: an interrupt does not end it
    }
  }

  @Override
  public void command(ByteBuffer out, Cancel cancel) {
    if (kind == DeviceKind.TALON_FX) {
      out.putDouble(volts).put((byte) 1);
    } else if (kind == DeviceKind.SERVO) {
      out.putDouble(1500);
    }
  }

  @Override
  public void stop(Cancel cancel) {
    cancel.check();
    stops.incrementAndGet();
  }
}
