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
