package io.github.integra3646.sim;

import java.util.function.Consumer;
import org.wpilib.framework.RobotBase;

/**
 * Connects a robot program to the INTEGRA simulator.
 *
 * <pre>{@code
 * // At the end of the robot constructor
 * IntegraSim.start(sim -> sim
 *     .talonFX("fl_drive", driveMotor)
 *     .cancoder("fl_abs", encoder)
 *     .pigeon2("imu", pigeon)
 *     .pdh("pdh", pdh));
 * }</pre>
 */
public final class IntegraSim {
  private IntegraSim() {}

  /**
   * Starts the bridge in desktop simulation. On a real robot this returns at once: {@code devices}
   * is not called and no other class of this library is loaded.
   */
  public static void start(Consumer<SimDevices> devices) {
    if (!RobotBase.isSimulation()) {
      return;
    }
    try {
      SimulationStarter.start(devices);
    } catch (Exception | LinkageError e) {
      // A simulator problem must never stop the robot program.
      System.err.println("integra-sim-bridge: not started: " + e);
    }
  }
}
