package first.robot;

import java.io.Closeable;
import java.io.DataInputStream;
import java.io.EOFException;
import java.io.IOException;
import java.net.InetAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.net.SocketException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.locks.LockSupport;

/**
 * A stand-in for the simulator with very simple physics: every motor is a first-order lag and the
 * robot moves with the average of its wheels, without turning. Written from docs/PROTOCOL.md on its
 * own, without the classes of the library.
 */
final class TestSimulator implements Closeable {
  private static final double STEP_S = 0.002;
  private static final double BATTERY_V = 12.0;
  private static final int[] STATE_DOUBLES = {0, 3, 3, 7, 26, 0};

  private record Device(int kind, String name) {}

  private final ServerSocket server;
  private final Thread thread;
  private final List<Device> devices = new ArrayList<>();
  // Per module: rotor position and speed of drive and steering, in rotations.
  private final double[][] drive = new double[4][2];
  private final double[][] steer = new double[4][2];
  private final double[] flywheel = new double[2];
  private volatile double pulse;
  private volatile Socket socket;
  private volatile double x;
  private volatile double y;
  private volatile boolean enabled;
  private volatile boolean paused;
  private volatile int connections;
  private volatile String problem = "nobody connected";

  TestSimulator(int port) throws IOException {
    server = new ServerSocket(port, 1, InetAddress.getByName("127.0.0.1"));
    thread = new Thread(this::run, "test-simulator");
    thread.start();
  }

  double x() {
    return x;
  }

  double y() {
    return y;
  }

  /** Rotations of the flywheel's motor per second. */
  double flywheelSpeed() {
    return flywheel[1];
  }

  /** What the servo of the flap gets, in microseconds. */
  double pulse() {
    return pulse;
  }

  boolean enabled() {
    return enabled;
  }

  /** Null while everything works. */
  String problem() {
    return problem;
  }

  /** Number of robot programs accepted so far. */
  int connections() {
    return connections;
  }

  void pause(boolean value) {
    paused = value;
  }

  private void run() {
    while (!server.isClosed()) {
      try (Socket link = server.accept()) {
        socket = link;
        link.setTcpNoDelay(true);
        serve(link);
      } catch (EOFException | SocketException e) {
        problem = "disconnected";
      } catch (IOException | RuntimeException e) {
        problem = e.toString();
      }
    }
  }

  private void serve(Socket link) throws IOException {
    DataInputStream in = new DataInputStream(link.getInputStream());
    ByteBuffer hello = receive(in, 1);
    text(hello);
    text(hello);
    text(hello);
    if (hello.getInt() == 0) {
      throw new IOException("the program does not show its number");
    }
    int count = hello.getShort();
    devices.clear();
    for (int i = 0; i < count; i++) {
      int kind = hello.get();
      hello.get();
      devices.add(new Device(kind, text(hello)));
    }
    ByteBuffer welcome = message(2);
    byte[] name = "test simulator".getBytes(StandardCharsets.UTF_8);
    welcome.putShort((short) name.length).put(name).putShort((short) count);
    welcome.put(new byte[2 * count]).putShort((short) 0);
    send(link, welcome);
    problem = null;
    connections = connections + 1;

    long next = System.nanoTime();
    for (int seq = 1; ; seq++) {
      while (paused) {
        LockSupport.parkNanos(1_000_000);
      }
      send(link, state(seq));
      apply(receive(in, 5), seq);
      next = Math.max(next + (long) (STEP_S * 1e9), System.nanoTime() - 20_000_000);
      LockSupport.parkNanos(next - System.nanoTime());
    }
  }

  private ByteBuffer state(int seq) {
    ByteBuffer out = message(4).putInt(seq).putDouble(BATTERY_V);
    for (Device device : devices) {
      double[] values = new double[STATE_DOUBLES[device.kind]];
      switch (device.kind) {
        case 1 -> {
          double[] rotor = rotor(device.name);
          values[0] = rotor[0];
          values[1] = rotor[1];
          values[2] = BATTERY_V;
        }
        case 2 -> {
          double[] rotor = steer[module(device.name)];
          values[0] = rotor[0] / SwerveModule.STEER_RATIO;
          values[1] = rotor[1] / SwerveModule.STEER_RATIO;
          values[2] = BATTERY_V;
        }
        case 3 -> values[6] = BATTERY_V;
        case 5 -> {}
        default -> {
          values[0] = BATTERY_V;
          values[2] = 7.5; // channel 0
        }
      }
      for (double value : values) {
        out.putDouble(value);
      }
    }
    return out;
  }

  private void apply(ByteBuffer command, int seq) throws IOException {
    if (command.getInt() != seq) {
      throw new IOException("the answer belongs to another STATE");
    }
    enabled = (command.get() & 1) != 0;
    for (Device device : devices) {
      if (device.kind == 1) {
        double volts = command.getDouble();
        command.get();
        double[] rotor = rotor(device.name);
        // About 100 rotations per second at 12 V, reached within 50 ms.
        rotor[1] += (volts / 12 * 100 - rotor[1]) * STEP_S / 0.05;
        rotor[0] += rotor[1] * STEP_S;
      } else if (device.kind == 5) {
        pulse = command.getDouble();
      }
    }
    double vx = 0;
    double vy = 0;
    for (int i = 0; i < 4; i++) {
      double speed = drive[i][1] / SwerveModule.DRIVE_RATIO * SwerveModule.WHEEL_CIRCUMFERENCE_M;
      double angle = 2 * Math.PI * steer[i][0] / SwerveModule.STEER_RATIO;
      vx += speed * Math.cos(angle) / 4;
      vy += speed * Math.sin(angle) / 4;
    }
    x += vx * STEP_S;
    y += vy * STEP_S;
  }

  private double[] rotor(String name) {
    if (name.equals("flywheel")) {
      return flywheel;
    }
    return (name.endsWith("_drive") ? drive : steer)[module(name)];
  }

  private static int module(String name) {
    return List.of("fl", "fr", "bl", "br").indexOf(name.substring(0, 2));
  }

  private static ByteBuffer message(int type) {
    return ByteBuffer.allocate(4096).order(ByteOrder.LITTLE_ENDIAN)
        .put("ISIM".getBytes(StandardCharsets.US_ASCII)).putShort((short) 2).put((byte) type)
        .put((byte) 0).putInt(0);
  }

  private static void send(Socket link, ByteBuffer message) throws IOException {
    message.putInt(8, message.position() - 12);
    link.getOutputStream().write(message.array(), 0, message.position());
  }

  private static ByteBuffer receive(DataInputStream in, int type) throws IOException {
    byte[] header = new byte[12];
    in.readFully(header);
    if (header[6] != type) {
      throw new IOException("message type " + header[6] + " instead of " + type);
    }
    byte[] payload = new byte[ByteBuffer.wrap(header).order(ByteOrder.LITTLE_ENDIAN).getInt(8)];
    in.readFully(payload);
    return ByteBuffer.wrap(payload).order(ByteOrder.LITTLE_ENDIAN);
  }

  private static String text(ByteBuffer in) {
    byte[] bytes = new byte[in.getShort()];
    in.get(bytes);
    return new String(bytes, StandardCharsets.UTF_8);
  }

  @Override
  public void close() throws IOException {
    server.close();
    paused = false;
    Socket link = socket;
    if (link != null) {
      link.close();
    }
  }
}
