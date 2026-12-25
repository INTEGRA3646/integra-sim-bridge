package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import java.util.stream.Stream;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.MethodOrderer;
import org.junit.jupiter.api.Order;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.TestMethodOrder;
import org.junit.jupiter.api.Timeout;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;

/** The whole robot program, driven through the bridge by a stand-in for the simulator. */
@Timeout(60)
@TestMethodOrder(MethodOrderer.OrderAnnotation.class)
class EndToEndTest {
  private static final int PORT = Integer.parseInt(System.getenv("INTEGRA_SIM_PORT"));

  private static TestSimulator simulator;
  private static Robot robot;
  private static Thread program;

  @BeforeAll
  static void startRobot() throws Exception {
    HAL.initialize();
    program =
        new Thread(
            () -> {
              robot = new Robot();
              robot.startCompetition();
            },
            "robot");
    program.setDaemon(true);
    program.start();
    // The robot program runs first and has to wait for the simulator.
    Thread.sleep(1500);
    simulator = new TestSimulator(PORT);
    waitFor(() -> simulator.problem() == null, () -> "no connection: " + simulator.problem());
  }

  @AfterAll
  static void stopRobot() throws Exception {
    set(RobotMode.TELEOPERATED, "Drive", false, 0);
    simulator.close();
    robot.endCompetition();
    program.join(5000);
  }

  private static void waitFor(BooleanSupplier condition, Supplier<String> message)
      throws InterruptedException {
    long end = System.nanoTime() + 15_000_000_000L;
    while (!condition.getAsBoolean()) {
      assertTrue(System.nanoTime() < end, message);
      Thread.sleep(10);
    }
  }

  private static void set(RobotMode mode, String opMode, boolean enabled, double forward) {
    long id =
        Stream.of(DriverStationSim.getOpModeOptions())
            .filter(option -> option.name.equals(opMode))
            .mapToLong((OpModeOption option) -> option.id)
            .findFirst()
            .orElseThrow();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(mode);
    DriverStationSim.setOpMode(id);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.setJoystickAxesAvailable(0, 0x3F);
    DriverStationSim.setJoystickAxis(0, Gamepad.Axis.LEFT_Y.value, -forward);
    DriverStationSim.notifyNewData();
  }

  @Test
  @Order(1)
  void autonomousDrivesTwoMeters() throws Exception {
    double start = simulator.x();
    set(RobotMode.AUTONOMOUS, "Drive 2 m", false, 0);
    Thread.sleep(200);
    set(RobotMode.AUTONOMOUS, "Drive 2 m", true, 0);
    waitFor(() -> simulator.x() - start > 1.95, () -> "only at " + (simulator.x() - start) + " m");
    Thread.sleep(1000);
    assertEquals(2.0, simulator.x() - start, 0.05);
    assertEquals(0.0, simulator.y(), 0.05);
    assertEquals(2.0, robot.drivetrain.pose().getX(), 0.05);
    assertEquals(7.5, robot.drivetrain.drawnCurrent(), 1e-9);
    set(RobotMode.AUTONOMOUS, "Drive 2 m", false, 0);
  }

  @Test
  @Order(2)
  void teleopStickMovesTheRobotAndDisableStopsIt() throws Exception {
    double start = simulator.x();
    set(RobotMode.TELEOPERATED, "Drive", true, 0.5);
    waitFor(() -> simulator.x() - start > 1, () -> "only at " + (simulator.x() - start) + " m");
    assertTrue(simulator.enabled());
    set(RobotMode.TELEOPERATED, "Drive", false, 0.5);
    waitFor(() -> !simulator.enabled(), () -> "still enabled");
    Thread.sleep(500);
    double stopped = simulator.x();
    Thread.sleep(300);
    assertEquals(stopped, simulator.x(), 0.001);
  }

  @Test
  @Order(3)
  void triggerSpinsTheFlywheelAndOpensTheFlap() throws Exception {
    DriverStationSim.setJoystickAxis(0, Gamepad.Axis.RIGHT_TRIGGER.value, 1);
    set(RobotMode.TELEOPERATED, "Drive", true, 0);
    waitFor(
        () -> simulator.flywheelSpeed() > 57 && simulator.pulse() == Launcher.OPEN_US,
        () -> simulator.flywheelSpeed() + " rotations per second, " + simulator.pulse() + " us");
    DriverStationSim.setJoystickAxis(0, Gamepad.Axis.RIGHT_TRIGGER.value, 0);
    set(RobotMode.TELEOPERATED, "Drive", true, 0);
    waitFor(() -> simulator.pulse() == 0, () -> "the flap still gets pulses");
    set(RobotMode.TELEOPERATED, "Drive", false, 0);
    waitFor(() -> Math.abs(simulator.flywheelSpeed()) < 1, () -> "the flywheel keeps turning");
  }

  @Test
  @Order(4)
  void survivesAFrozenSimulator() throws Exception {
    int before = simulator.connections();
    simulator.pause(true);
    Thread.sleep(1500);
    simulator.pause(false);
    waitFor(() -> simulator.connections() > before, () -> "no reconnect: " + simulator.problem());
    double start = simulator.x();
    set(RobotMode.TELEOPERATED, "Drive", true, 0.5);
    waitFor(() -> simulator.x() - start > 0.5, () -> "does not drive after the reconnect");
    assertNull(simulator.problem());
    assertTrue(program.isAlive());
  }
}
