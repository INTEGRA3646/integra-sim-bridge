package io.github.integra3646.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;
import java.io.IOException;
import java.net.InetAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.net.SocketTimeoutException;
import java.nio.ByteBuffer;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.locks.LockSupport;
import java.util.stream.Collectors;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.CallbackStore;
import org.wpilib.simulation.SystemcoreSim;

/** Start and end of the bridge through the public API, with real Phoenix devices. */
@Timeout(20)
class SessionTest {
  private static final CANBus BUS = new CANBus(CANPort.CAN_S0);

  @TempDir Path folder;
  private ServerSocket server;

  @BeforeEach
  void listen() throws IOException {
    HAL.initialize();
    int port = Integer.parseInt(System.getenv(SimulationStarter.PORT_VARIABLE));
    server = new ServerSocket(port, 4, InetAddress.getByName("127.0.0.1"));
  }

  @AfterEach
  void stop() throws IOException {
    server.close();
  }

  private static IntegraSim start(String name, int id) {
    return IntegraSim.start(sim -> sim.talonFX(name, new TalonFX(id, BUS)));
  }

  private static boolean running() {
    return Thread.getAllStackTraces().keySet().stream()
        .anyMatch(thread -> thread.getName().equals("integra-sim-bridge"));
  }

  /** Saying that it has ended is the last thing a bridge does; its thread is gone right after. */
  private static boolean stopped() throws InterruptedException {
    for (int i = 0; i < 20 && running(); i++) {
      Thread.sleep(10);
    }
    return !running();
  }

  /** The next connection has to come from the bridge with this device. */
  private Socket helloFrom(String name) throws IOException {
    Socket socket = server.accept();
    byte[] header = socket.getInputStream().readNBytes(Protocol.HEADER_BYTES);
    int length = Protocol.header(Protocol.buffer(header.length).put(header).flip()).length();
    String hello = new String(socket.getInputStream().readNBytes(length), StandardCharsets.UTF_8);
    assertTrue(hello.contains(name), hello);
    return socket;
  }

  @Test
  void closeEndsThePendingReadAndASecondRobotCanStart() throws Exception {
    IntegraSim first = start("first_robot", 60);
    try (Socket socket = helloFrom("first_robot")) {
      long before = System.nanoTime();
      first.close(); // the bridge waits for the WELCOME now
      assertTrue(System.nanoTime() - before < 500_000_000L);
      assertTrue(stopped());
      assertEquals(-1, socket.getInputStream().read());
    }
    try (IntegraSim second = start("second_robot", 61);
        Socket socket = helloFrom("second_robot")) {
      first.close(); // must not end the second one
      assertTrue(running());
    }
    assertTrue(stopped());
  }

  @Test
  void aSecondRobotReplacesOneThatWasNotClosed() throws Exception {
    start("first_robot", 60);
    try (Socket old = helloFrom("first_robot");
        IntegraSim second = start("second_robot", 61);
        Socket socket = helloFrom("second_robot")) {
      assertEquals(-1, old.getInputStream().read());
    }
    assertTrue(stopped());
  }

  /**
   * The bridge writes the input voltage, and WPILib calls the robot's own callback for it. That may
   * take longer than close() waits. The next bridge has to wait, but not the robot program.
   */
  @Test
  void aReplacementWaitsForARobotCallbackEvenAfterClose() throws Exception {
    TalonFX motor = new TalonFX(62, BUS);
    CountDownLatch entered = new CountDownLatch(1);
    CountDownLatch release = new CountDownLatch(1);
    try (CallbackStore callback =
        SystemcoreSim.registerVInVoltageCallback(
            (name, value) -> {
              entered.countDown();
              awaitQuietly(release);
            },
            false);
        // Closed before the callback, which cannot be removed while it runs.
        AutoCloseable letGo = release::countDown) {
      IntegraSim first = IntegraSim.start(sim -> sim.talonFX("first_robot", motor));
      try (Socket socket = helloFrom("first_robot")) {
        sendWelcomeAndState(socket);
        assertTrue(entered.await(5, TimeUnit.SECONDS));
        first.close(); // gives up after a while
        long before = System.nanoTime();
        IntegraSim second = IntegraSim.start(sim -> sim.talonFX("second_robot", motor));
        assertTrue(System.nanoTime() - before < 500_000_000L, "start() waits for the callback");
        server.setSoTimeout(1500); // longer than close() waits
        assertThrows(SocketTimeoutException.class, server::accept);
        release.countDown();
        helloFrom("second_robot").close();
        second.close();
      }
    }
    assertTrue(stopped());
  }

  private static void sendWelcomeAndState(Socket socket) throws IOException {
    ByteBuffer welcome = Protocol.begin(Protocol.WELCOME, 64);
    Protocol.putString(welcome, "test sim", 64);
    welcome.putShort((short) 1).put(Protocol.MATCHED).put(Protocol.KRAKEN_X60).putShort((short) 0);
    ByteBuffer state = Protocol.begin(Protocol.STATE, 64);
    state.putInt(1).putDouble(7.5).putDouble(0).putDouble(0).putDouble(7.5);
    for (ByteBuffer message : List.of(Protocol.finish(welcome), Protocol.finish(state))) {
      socket.getOutputStream().write(message.array(), 0, message.limit());
    }
  }

  private static void awaitQuietly(CountDownLatch latch) {
    while (latch.getCount() > 0) {
      LockSupport.parkNanos(1_000_000);
    }
  }

  /**
   * WPILib calls HAL.shutdown() at the end of every robot program. From then on no bridge may run
   * in this process, so each case needs a process of its own.
   */
  @ParameterizedTest
  @EnumSource(ShutdownCase.class)
  void nothingRunsOnceTheHalShutsDown(ShutdownCase shutdown) throws Exception {
    assertEquals("passed", runInOwnProcess(Shutdown.class, shutdown.name(), 0));
    server.setSoTimeout(200);
    try {
      while (true) {
        helloFrom("first_robot").close();
      }
    } catch (SocketTimeoutException e) {
      // The second robot has never connected.
    }
  }

  enum ShutdownCase {
    /** The normal end, then a test that initializes the HAL for the next robot. */
    START_AFTERWARDS,
    /** Another callback of the shutdown still runs, ours has already ended the first bridge. */
    START_AFTER_OUR_CALLBACK,
    /** The same, but our callback has not had its turn yet. */
    START_BEFORE_OUR_CALLBACK,
    /** The window was closed while the robot was still being constructed. */
    FIRST_START_DURING_SHUTDOWN,
    SHUTDOWN_WHILE_LISTING_DEVICES,
  }

  static final class Shutdown {
    private static final CountDownLatch HELD = new CountDownLatch(1);
    private static final CountDownLatch RELEASE = new CountDownLatch(1);

    public static void main(String[] args) throws Exception {
      try {
        HAL.initialize();
        run(ShutdownCase.valueOf(args[0]));
        Thread.sleep(300);
        assertTrue(stopped(), "a bridge runs after the shutdown");
        System.out.println("passed");
      } catch (Throwable e) {
        System.out.println(e);
      }
      System.exit(0);
    }

    private static void run(ShutdownCase shutdown) throws Exception {
      switch (shutdown) {
        case START_AFTERWARDS -> {
          startFirst();
          HAL.shutdown();
          assertTrue(stopped(), "the shutdown did not end the bridge");
          assertTrue(HAL.initialize());
          startSecond();
        }
        case START_AFTER_OUR_CALLBACK -> {
          startFirst();
          startSecondWhileHeld(true);
        }
        case START_BEFORE_OUR_CALLBACK -> startSecondWhileHeld(false);
        case FIRST_START_DURING_SHUTDOWN -> startSecondWhileHeld(true);
        case SHUTDOWN_WHILE_LISTING_DEVICES ->
            IntegraSim.start(
                sim -> {
                  HAL.shutdown();
                  sim.talonFX("second_robot", new TalonFX(2, BUS));
                });
      }
    }

    private static void startSecondWhileHeld(boolean holdLast) throws Exception {
      HalShutdown.run(
          () -> {
            HELD.countDown();
            awaitQuietly(RELEASE);
          });
      if (!holdLast) {
        startFirst();
      }
      Thread shutdown = new Thread(HAL::shutdown);
      shutdown.start();
      HELD.await();
      startSecond();
      Thread.sleep(300);
      RELEASE.countDown();
      shutdown.join();
    }

    private static void startFirst() {
      SessionTest.start("first_robot", 1);
      assertTrue(running());
    }

    private static void startSecond() {
      IntegraSim.start(
          sim -> {
            System.out.println("the device list was requested");
            sim.talonFX("second_robot", new TalonFX(2, BUS));
          });
    }
  }

  @Test
  void aSecondThreadDoesNotStartBeforeTheShutdownIsFollowed() throws Exception {
    assertEquals("passed", runInOwnProcess(TwoThreads.class, "", 0));
  }

  static final class TwoThreads {
    public static void main(String[] args) throws Exception {
      HAL.initialize();
      Thread other = new Thread(() -> IntegraSim.start(sim -> {}));
      other.start();
      LockSupport.parkNanos(500_000); // the other one is busy with its first start now
      IntegraSim.start(sim -> {});
      HAL.shutdown();
      other.join();
      System.out.println(stopped() ? "passed" : "java.: a bridge runs after the shutdown");
      System.exit(0);
    }
  }

  @Test
  void nothingStartsWhileTheProcessEnds() throws Exception {
    assertEquals("passed", runInOwnProcess(StartWhileEnding.class, "", 0));
  }

  static final class StartWhileEnding {
    public static void main(String[] args) {
      HAL.initialize();
      Runtime.getRuntime().addShutdownHook(new Thread(StartWhileEnding::startTwice));
      System.exit(0);
    }

    private static void startTwice() {
      IntegraSim.start(sim -> {});
      IntegraSim.start(sim -> {});
      System.out.println(running() ? "java.: a bridge runs in an ending process" : "passed");
    }
  }

  /** Exiting inside the device list used to wait for itself. */
  @Test
  void theProgramCanExitWhileItListsItsDevices() throws Exception {
    runInOwnProcess(ExitWhileListing.class, "", 7);
  }

  static final class ExitWhileListing {
    public static void main(String[] args) {
      HAL.initialize();
      IntegraSim.start(sim -> {});
      IntegraSim.start(sim -> System.exit(7));
    }
  }

  /** Returns what the program said, without the messages of WPILib, Phoenix and the bridge. */
  private String runInOwnProcess(Class<?> main, String argument, int exitCode) throws Exception {
    Path output = folder.resolve("output.txt");
    Process process =
        new ProcessBuilder(
                Path.of(System.getProperty("java.home"), "bin", "java").toString(),
                "--enable-native-access=ALL-UNNAMED",
                "-Djava.library.path=" + System.getProperty("java.library.path"),
                "-cp",
                System.getProperty("java.class.path"),
                main.getName(),
                argument)
            .redirectErrorStream(true)
            .redirectOutput(output.toFile())
            .start();
    try {
      assertTrue(process.waitFor(15, TimeUnit.SECONDS), "the program hangs");
    } finally {
      process.destroyForcibly();
    }
    String text = Files.readString(output);
    assertEquals(exitCode, process.exitValue(), text);
    return text.lines()
        .filter(line -> line.matches("passed|the device list .*|org\\.opentest4j.*|java\\..*"))
        .collect(Collectors.joining("\n"));
  }

  @Test
  void aBrokenDeviceListDoesNotReachTheRobotProgram() throws Exception {
    IntegraSim.start(
            sim -> {
              throw new StackOverflowError();
            })
        .close();
    assertTrue(stopped());
  }
}
