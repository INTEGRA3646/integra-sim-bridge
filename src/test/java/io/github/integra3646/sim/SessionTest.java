package io.github.integra3646.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;
import java.io.IOException;
import java.net.InetAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.hal.HAL;

/** Start and end of the bridge through the public API, with real Phoenix devices. */
@Timeout(20)
class SessionTest {
  private static final CANBus BUS = new CANBus(CANPort.CAN_S0);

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
      assertFalse(running());
      assertEquals(-1, socket.getInputStream().read());
    }
    try (IntegraSim second = start("second_robot", 61);
        Socket socket = helloFrom("second_robot")) {
      first.close(); // must not end the second one
      assertTrue(running());
    }
    assertFalse(running());
  }

  @Test
  void aSecondRobotReplacesOneThatWasNotClosed() throws Exception {
    start("first_robot", 60);
    try (Socket old = helloFrom("first_robot");
        IntegraSim second = start("second_robot", 61);
        Socket socket = helloFrom("second_robot")) {
      assertEquals(-1, old.getInputStream().read());
    }
    assertFalse(running());
  }

  /** WPILib calls this at the end of every robot program, before it ends the process. */
  @Test
  void halShutdownEndsTheBridge() throws Exception {
    for (String name : new String[] {"first_robot", "second_robot"}) {
      start(name, 62);
      try (Socket socket = helloFrom(name)) {
        HAL.shutdown();
        assertFalse(running());
        assertEquals(-1, socket.getInputStream().read());
      }
    }
  }

  /** Exiting inside the device list used to wait for itself. */
  @Test
  void theProgramCanExitWhileItListsItsDevices() throws Exception {
    Process process =
        new ProcessBuilder(
                Path.of(System.getProperty("java.home"), "bin", "java").toString(),
                "--enable-native-access=ALL-UNNAMED",
                "-Djava.library.path=" + System.getProperty("java.library.path"),
                "-cp",
                System.getProperty("java.class.path"),
                ExitWhileListing.class.getName())
            .redirectErrorStream(true)
            .redirectOutput(ProcessBuilder.Redirect.DISCARD)
            .start();
    try {
      assertTrue(process.waitFor(15, TimeUnit.SECONDS), "the program hangs");
      assertEquals(7, process.exitValue());
    } finally {
      process.destroyForcibly();
    }
  }

  static final class ExitWhileListing {
    public static void main(String[] args) {
      HAL.initialize();
      IntegraSim.start(sim -> {});
      IntegraSim.start(sim -> System.exit(7));
    }
  }

  @Test
  void aBrokenDeviceListDoesNotReachTheRobotProgram() {
    IntegraSim.start(
            sim -> {
              throw new StackOverflowError();
            })
        .close();
    assertFalse(running());
  }
}
