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
public final class IntegraSim implements AutoCloseable {
  private final Runnable stop;

  private IntegraSim(Runnable stop) {
    this.stop = stop;
  }

  /**
   * Starts the bridge in desktop simulation. On a real robot this does nothing: {@code devices} is
   * not called and no simulation class of this library is loaded.
   *
   * @return the running bridge. Robot programs can ignore it, the bridge ends with the program.
   */
  public static IntegraSim start(Consumer<SimDevices> devices) {
    boolean simulation;
    try {
      simulation = RobotBase.isSimulation();
    } catch (Throwable e) {
      // Native code. Whatever goes wrong there, a robot in a match has to go on.
      simulation = false;
    }
    Runnable stop = null;
    if (simulation) {
      try {
        stop = SimulationStarter.start(devices);
      } catch (Throwable e) {
        // A simulator problem must never stop the robot program.
        System.err.println("integra-sim-bridge: not started: " + e);
      }
    }
    return new IntegraSim(stop);
  }

  /** Ends the bridge. Only needed by tests that create several robots in one process. */
  @Override
  public void close() {
    if (stop != null) {
      stop.run();
    }
  }
}
