package io.github.integra3646.sim;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.DataInputStream;
import java.io.IOException;
import java.net.InetAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.net.SocketTimeoutException;
import java.nio.ByteBuffer;
import java.util.List;
import java.util.Random;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.locks.LockSupport;
import java.util.function.BooleanSupplier;
import java.util.stream.IntStream;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;

/** What the bridge does when the simulator is absent, slow, restarted, wrong or broken. */
@Timeout(20)
class BridgeTest {
  private final FakeDevice motor = new FakeDevice(DeviceKind.TALON_FX, "drive", 1);
  private final FakeDevice extra = new FakeDevice(DeviceKind.TALON_FX, "climber", 2);
  private final List<FakeDevice> devices = List.of(motor, extra);
  private final List<String> log = new CopyOnWriteArrayList<>();
  private volatile double inputVoltage;
  private ServerSocket server;
  private volatile Bridge bridge;

  @BeforeEach
  void listen() throws IOException {
    server = listenOn(0);
  }

  private static ServerSocket listenOn(int port) throws IOException {
    ServerSocket socket = new ServerSocket();
    socket.setReuseAddress(true);
    socket.bind(new java.net.InetSocketAddress(InetAddress.getByName("127.0.0.1"), port));
    return socket;
  }

  @AfterEach
  void stop() throws Exception {
    if (bridge != null) {
      bridge.close();
    }
    server.close();
  }

  private void startBridge() {
    bridge = new Bridge(server.getLocalPort(), new Bridge.Versions("w", "p", "b", 7), devices,
        () -> true, v -> inputVoltage = v, log::add);
    bridge.start(null);
  }

  private static byte[] read(Socket socket) throws IOException {
    DataInputStream in = new DataInputStream(socket.getInputStream());
    byte[] header = in.readNBytes(12);
    if (header.length < 12) {
      return new byte[0];
    }
    int length = ByteBuffer.wrap(header).order(java.nio.ByteOrder.LITTLE_ENDIAN).getInt(8);
    byte[] payload = in.readNBytes(length);
    byte[] all = java.util.Arrays.copyOf(header, 12 + length);
    System.arraycopy(payload, 0, all, 12, length);
    return all;
  }

  private static void send(Socket socket, ByteBuffer message) throws IOException {
    socket.getOutputStream().write(message.array(), 0, message.limit());
  }

  /** Accepts the first device and does not know the second. */
  private Socket welcomed() throws IOException {
    Socket socket = server.accept();
    assertEquals(Protocol.HELLO, read(socket)[6]);
    ByteBuffer out = Protocol.begin(Protocol.WELCOME, 256);
    Protocol.putString(out, "test sim", 64);
    out.putShort((short) 2).put(Protocol.MATCHED).put(Protocol.KRAKEN_X44);
    out.put(Protocol.UNKNOWN_NAME).put((byte) 0);
    out.putShort((short) 1).put(DeviceKind.PIGEON2.id);
    Protocol.putString(out, "imu", 64);
    send(socket, Protocol.finish(out));
    return socket;
  }

  private static ByteBuffer state(int seq, double position) {
    ByteBuffer out = Protocol.begin(Protocol.STATE, 60);
    out.putInt(seq).putDouble(11.5);
    out.putDouble(position).putDouble(2).putDouble(11);
    out.putDouble(9).putDouble(9).putDouble(9);
    return Protocol.finish(out);
  }

  private static void await(BooleanSupplier condition) throws InterruptedException {
    long end = System.nanoTime() + 8_000_000_000L;
    while (!condition.getAsBoolean()) {
      assertTrue(System.nanoTime() < end, "nothing happened in time");
      Thread.sleep(5);
    }
  }

  private boolean logged(String part) {
    return log.stream().anyMatch(line -> line.contains(part));
  }

  @Test
  void exchangesStateAndCommand() throws Exception {
    motor.volts = 4.5;
    startBridge();
    try (Socket socket = welcomed()) {
      send(socket, state(42, 1.25));
      ByteBuffer command = ByteBuffer.wrap(read(socket)).order(java.nio.ByteOrder.LITTLE_ENDIAN);
      assertEquals(Protocol.COMMAND, command.get(6));
      assertEquals(42, command.getInt(12));
      assertEquals(1, command.get(16));
      assertEquals(4.5, command.getDouble(17));
      assertArrayEquals(new double[] {1.25, 2, 11}, motor.state);
      assertEquals(11.5, inputVoltage);
      assertEquals(Protocol.KRAKEN_X44, motor.model);
      assertEquals(0, extra.applied.get(), "an unmatched device must not be touched");
    }
  }

  @Test
  void listsUnmatchedDevicesOfBothSides() throws Exception {
    startBridge();
    try (Socket socket = welcomed()) {
      await(() -> logged("connected to test sim, 1 of 2 devices matched"));
      assertTrue(logged("talonFX \"climber\": the simulator has no device with this name"));
      assertTrue(logged("pigeon2 \"imu\": in the simulator, but not in the robot code"));
    }
  }

  @Test
  void waitsForAnAbsentSimulator() throws Exception {
    int port = server.getLocalPort();
    server.close();
    startBridge();
    Thread.sleep(600);
    server = listenOn(port);
    welcomed().close();
    assertEquals(1, log.stream().filter(line -> line.contains("waiting")).count());
  }

  @Test
  void stopsMotionWhenSilentAndGoesOnWhenTheSimulatorReturns() throws Exception {
    startBridge();
    try (Socket socket = welcomed()) {
      send(socket, state(1, 1));
      read(socket);
      long before = System.nanoTime();
      await(() -> motor.stops.get() == 1);
      double silent = (System.nanoTime() - before) / 1e6;
      assertTrue(silent > 80 && silent < 400, "stopped after " + silent + " ms");
      send(socket, state(2, 5));
      read(socket);
      assertEquals(5, motor.state[0]);
      assertEquals(0, extra.stops.get());
    }
  }

  @Test
  void reconnectsAfterARestartAndAfterSilence() throws Exception {
    startBridge();
    try (Socket first = welcomed()) {
      send(first, state(1, 1));
      read(first);
    }
    try (Socket second = welcomed()) { // stays open, but says nothing
      long before = System.nanoTime();
      try (Socket third = welcomed()) {
        assertTrue(System.nanoTime() - before > 900_000_000L);
        send(third, state(1, 3));
        read(third);
        assertEquals(3, motor.state[0]);
      }
    }
    assertTrue(logged("went silent"));
    assertTrue(motor.stops.get() >= 1);
  }

  @Test
  void keepsAMessageThatArrivesInPieces() throws Exception {
    startBridge();
    try (Socket socket = welcomed()) {
      byte[] message = new byte[state(1, 7).limit()];
      state(1, 7).get(message);
      // Longer in total than the silence limit, but far from the limit for giving up.
      for (int from = 0; from < message.length; from += 15) {
        socket.getOutputStream().write(message, from, Math.min(15, message.length - from));
        Thread.sleep(30);
      }
      read(socket);
      assertEquals(7, motor.state[0]);
    }
  }

  /** With many motors the answers are large enough to fill the TCP buffers quickly. */
  @Test
  void hangsUpOnASimulatorThatNeverReads() throws Exception {
    List<FakeDevice> motors =
        IntStream.range(0, Protocol.MAX_DEVICES)
            .mapToObj(i -> new FakeDevice(DeviceKind.TALON_FX, "motor" + i, i))
            .toList();
    bridge = new Bridge(server.getLocalPort(), new Bridge.Versions("w", "p", "b", 7), motors,
        () -> true, v -> inputVoltage = v, log::add);
    bridge.start(null);
    try (Socket deaf = server.accept()) {
      read(deaf);
      ByteBuffer welcome = Protocol.begin(Protocol.WELCOME, 1024);
      Protocol.putString(welcome, "deaf sim", 64);
      welcome.putShort((short) motors.size()).put(new byte[2 * motors.size()]).putShort((short) 0);
      send(deaf, Protocol.finish(welcome));
      ByteBuffer state = Protocol.begin(Protocol.STATE, Protocol.stateBytes(motors));
      state.put(new byte[Protocol.stateBytes(motors)]);
      Protocol.finish(state);
      Thread sender =
          Thread.ofVirtual().start(
              () -> {
                try {
                  while (true) {
                    send(deaf, state);
                    LockSupport.parkNanos(1_300_000); // slower than a flood
                  }
                } catch (IOException e) {
                  // The bridge has hung up.
                }
              });
      server.setSoTimeout(15_000);
      server.accept().close(); // the bridge is back
      sender.join();
    }
    assertTrue(logged("does not read our answers"));
  }

  @Test
  void acceptsABurstAfterAHiccup() throws Exception {
    startBridge();
    try (Socket socket = welcomed()) {
      Thread.sleep(60); // the hiccup
      for (int seq = 1; seq <= 40; seq++) {
        send(socket, state(seq, 1));
      }
      for (int seq = 1; seq <= 40; seq++) {
        read(socket);
      }
      assertEquals(40, motor.applied.get());
    }
  }

  /** Nothing of a flood may wait in the TCP buffers and look like a living simulator later. */
  @Test
  void hangsUpOnAFlood() throws Exception {
    startBridge();
    long start = System.nanoTime();
    try (Socket socket = welcomed()) {
      Thread.ofVirtual().start(
          () -> {
            try {
              while (read(socket).length > 0) {
                // This simulator does read the answers.
              }
            } catch (IOException e) {
              // The bridge has hung up.
            }
          });
      Thread.ofVirtual().start(
          () -> {
            try {
              for (int seq = 1; ; seq++) {
                send(socket, state(seq, 1));
              }
            } catch (IOException e) {
              // The bridge has hung up.
            }
          });
      server.setSoTimeout(5000);
      try (Socket next = welcomed()) {
        double ms = (System.nanoTime() - start) / 1e6;
        int applied = motor.applied.get();
        assertTrue(applied <= 51 + ms, applied + " states in " + ms + " ms");
        assertEquals(1, motor.stops.get());
        send(next, state(1, 8));
        read(next);
        assertEquals(8, motor.state[0]);
      }
    }
    assertTrue(logged("more than 1000 states per second"));
  }

  @Test
  void closingFromACallbackTouchesNoDeviceAnyMore() throws Exception {
    CountDownLatch returned = new CountDownLatch(1);
    bridge = new Bridge(server.getLocalPort(), new Bridge.Versions("w", "p", "b", 7), devices,
        () -> true, v -> {
          bridge.close();
          returned.countDown();
        }, log::add);
    bridge.start(null);
    try (Socket socket = welcomed()) {
      send(socket, state(1, 1));
      assertTrue(returned.await(500, TimeUnit.MILLISECONDS), "close() waits for its own thread");
      assertEquals(0, read(socket).length);
      bridge.close();
      assertEquals(0, motor.applied.get() + motor.stops.get());
    }
  }

  @Test
  void closeWaitsEvenIfTheCallerIsInterrupted() throws Exception {
    startBridge();
    try (Socket socket = welcomed()) {
      motor.pause = new CountDownLatch(1);
      send(socket, state(1, 1));
      await(() -> motor.applied.get() == 1);
      Thread.ofVirtual().start(
          () -> {
            LockSupport.parkNanos(200_000_000);
            motor.pause.countDown();
          });
      Thread.currentThread().interrupt();
      bridge.close();
      assertTrue(Thread.interrupted(), "the interruption must not get lost");
      assertTrue(bridge.ended());
    }
  }

  @Test
  void aReplacementWaitsForAWorkerThatIsStuck() throws Exception {
    startBridge();
    Bridge first = bridge;
    try (Socket socket = welcomed()) {
      motor.pause = new CountDownLatch(1);
      send(socket, state(1, 1));
      await(() -> motor.applied.get() == 1);
      first.close(); // gives up waiting after a while
      assertFalse(first.ended());
      Bridge second = new Bridge(server.getLocalPort(), new Bridge.Versions("w", "p", "b", 7),
          List.of(), () -> true, v -> {}, log::add);
      second.start(first);
      second.cancel(); // replaced before it could begin
      bridge = new Bridge(server.getLocalPort(), new Bridge.Versions("w", "p", "b", 7), List.of(),
          () -> true, v -> {}, log::add);
      bridge.start(second);
      server.setSoTimeout(400);
      assertThrows(SocketTimeoutException.class, server::accept);
      motor.pause.countDown();
      server.setSoTimeout(3000);
      server.accept().close();
      assertTrue(first.ended());
      assertEquals(1, motor.applied.get());
      assertEquals(0, motor.stops.get());
    }
  }

  @Test
  void printsTheReasonOfARefusalOnce() throws Exception {
    startBridge();
    for (int i = 0; i < 2; i++) {
      try (Socket socket = server.accept()) {
        read(socket);
        ByteBuffer out = Protocol.begin(Protocol.REFUSE, 256);
        Protocol.putString(out, "needs WPILib X\nthe robot has w", 1024);
        send(socket, Protocol.finish(out));
      }
    }
    await(() -> logged("needs WPILib X"));
    assertEquals(1, log.stream().filter(line -> line.contains("refused")).count());
    assertEquals(0, motor.applied.get());
  }

  @Test
  void refusalOfANewerProtocolIsStillReadable() throws Exception {
    startBridge();
    try (Socket socket = server.accept()) {
      read(socket);
      ByteBuffer out = Protocol.begin(Protocol.REFUSE, 256);
      Protocol.putString(out, "protocol 9 needed", 1024);
      socket.getOutputStream().write(Protocol.finish(out).putShort(4, (short) 9).array(), 0,
          out.limit());
      await(() -> logged("protocol 9 needed"));
    }
  }

  @Test
  void survivesGarbageAtEveryStage() throws Exception {
    Random random = new Random(3646);
    startBridge();
    for (int round = 0; round < 3; round++) {
      byte[] junk = new byte[4000];
      random.nextBytes(junk);
      try (Socket socket = round == 0 ? server.accept() : welcomed()) {
        socket.getOutputStream().write(junk);
      } catch (IOException e) {
        // The bridge may hang up while we are still writing.
      }
    }
    ByteBuffer broken = state(1, Double.NaN);
    try (Socket socket = welcomed()) {
      send(socket, broken);
      await(() -> logged("impossible number"));
    }
    assertEquals(0, motor.applied.get(), "garbage must not reach a device");
    try (Socket socket = welcomed()) {
      send(socket, state(1, 2));
      read(socket);
      assertEquals(2, motor.state[0]);
    }
  }
}
