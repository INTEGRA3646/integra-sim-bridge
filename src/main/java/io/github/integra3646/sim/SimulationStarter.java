package io.github.integra3646.sim;

import com.ctre.phoenix6.hardware.core.CoreCANcoder;
import com.ctre.phoenix6.hardware.core.CorePigeon2;
import com.ctre.phoenix6.hardware.core.CoreTalonFX;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import java.nio.charset.StandardCharsets;
import java.security.CodeSource;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Consumer;
import java.util.function.Supplier;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.simulation.SystemcoreSim;
import org.wpilib.system.WPILibVersion;

/** Collects the devices and starts the bridge. Only loaded in simulation. */
final class SimulationStarter implements SimDevices {
  static final int DEFAULT_PORT = 3646;
  static final String PORT_VARIABLE = "INTEGRA_SIM_PORT";

  private static final Pattern PHOENIX_JAR = Pattern.compile("wpiapi-java-([^/]+)\\.jar$");

  private static final AtomicReference<Bridge> CURRENT = new AtomicReference<>();
  private static final AtomicBoolean HAL_HOOKED = new AtomicBoolean();
  private static final AtomicBoolean JVM_HOOKED = new AtomicBoolean();
  private static volatile boolean exiting;

  private final List<Device> devices = new ArrayList<>();

  /**
   * Returns what ends this bridge. A second robot in the same process replaces the first. There are
   * no locks here: the device list is robot code and may do anything, even end the process.
   */
  static Runnable start(Consumer<SimDevices> configure) {
    SimulationStarter list = new SimulationStarter();
    configure.accept(list);
    endWithTheProgram();
    Bridge bridge =
        new Bridge(
            port(System.getenv(PORT_VARIABLE)),
            versions(),
            list.devices,
            () -> RobotState.isEnabled() && !RobotState.isEStopped(),
            SystemcoreSim::setVInVoltage,
            SimulationStarter::log);
    Bridge previous = CURRENT.getAndSet(bridge);
    if (previous != null) {
      log("start was called again, the new device list replaces the old one");
      previous.cancel();
    }
    if (exiting) {
      bridge.cancel(); // the shutdown hook may have looked before this bridge was there
    }
    bridge.start(previous);
    return () -> {
      bridge.close();
      CURRENT.compareAndSet(bridge, null);
    };
  }

  /**
   * A robot program that ends goes through HAL.shutdown(). One that is stopped from outside, or
   * calls System.exit() itself, only runs the hooks of the JVM.
   */
  private static void endWithTheProgram() {
    if (JVM_HOOKED.compareAndSet(false, true)) {
      Runtime.getRuntime()
          .addShutdownHook(
              new Thread(
                  () -> {
                    exiting = true;
                    closeCurrent();
                  },
                  "integra-sim-stop"));
    }
    if (HAL_HOOKED.compareAndSet(false, true)) {
      try {
        HalShutdown.run(
            () -> {
              HAL_HOOKED.set(false);
              closeCurrent();
            });
      } catch (ReflectiveOperationException | RuntimeException | LinkageError e) {
        log("cannot follow the shutdown of the HAL, only that of the process: " + e);
      }
    }
  }

  private static void closeCurrent() {
    Bridge bridge = CURRENT.getAndSet(null);
    if (bridge != null) {
      bridge.close();
    }
  }

  static int port(String text) {
    if (text == null || text.isBlank()) {
      return DEFAULT_PORT;
    }
    try {
      int port = Integer.parseInt(text.strip());
      if (port > 0 && port < 65536) {
        return port;
      }
    } catch (NumberFormatException e) {
      // Reported below.
    }
    log(PORT_VARIABLE + "=" + text + " is not a port number, using " + DEFAULT_PORT);
    return DEFAULT_PORT;
  }

  static Bridge.Versions versions() {
    String bridge = IntegraSim.class.getPackage().getImplementationVersion();
    return new Bridge.Versions(
        wpilibVersion(), phoenixVersion(), bridge == null ? "development" : bridge);
  }

  /** Read by reflection: javac would copy the constant of the WPILib this library was built with. */
  private static String wpilibVersion() {
    try {
      return (String) WPILibVersion.class.getField("Version").get(null);
    } catch (ReflectiveOperationException e) {
      return "unknown";
    }
  }

  /**
   * The native version number has no beta part (27.0.0-beta-1 answers 27.0.0), so the name of the
   * jar is asked first.
   */
  static String phoenixVersion() {
    CodeSource source = Unmanaged.class.getProtectionDomain().getCodeSource();
    if (source != null && source.getLocation() != null) {
      Matcher name = PHOENIX_JAR.matcher(source.getLocation().getPath());
      if (name.find()) {
        return name.group(1);
      }
    }
    int version = Unmanaged.getPhoenixVersion();
    return (version >> 16 & 0xFF) + "." + (version >> 8 & 0xFF) + "." + (version & 0xFF);
  }

  private static void log(String message) {
    System.out.println("integra-sim-bridge: " + message);
  }

  // -- device list -------------------------------------------------------------------------------

  private SimDevices add(String name, Supplier<Device> device) {
    String problem = problem(name);
    if (problem == null) {
      try {
        devices.add(device.get());
      } catch (RuntimeException e) {
        problem = e.toString();
      }
    }
    if (problem != null) {
      log("device \"" + name + "\" is left out: " + problem);
    }
    return this;
  }

  private String problem(String name) {
    if (name == null || name.isBlank()) {
      return "it needs a name";
    }
    if (name.getBytes(StandardCharsets.UTF_8).length > Protocol.MAX_NAME_BYTES) {
      return "the name is longer than " + Protocol.MAX_NAME_BYTES + " bytes";
    }
    if (devices.stream().anyMatch(d -> d.name().equals(name))) {
      return "the name is already used";
    }
    if (devices.size() == Protocol.MAX_DEVICES) {
      return "there are more than " + Protocol.MAX_DEVICES + " devices";
    }
    return null;
  }

  @Override
  public SimDevices talonFX(String name, CoreTalonFX motor) {
    return add(name, () -> new PhoenixDevices.TalonFx(name, motor));
  }

  @Override
  public SimDevices talonFX(String name, CoreTalonFX motor, ChassisReference orientation) {
    return add(
        name,
        () -> {
          motor.getSimState().Orientation = orientation;
          return new PhoenixDevices.TalonFx(name, motor);
        });
  }

  @Override
  public SimDevices cancoder(String name, CoreCANcoder encoder) {
    return add(name, () -> new PhoenixDevices.Cancoder(name, encoder, null));
  }

  @Override
  public SimDevices cancoder(
      String name, CoreCANcoder encoder, ChassisReference orientation, double magnetOffset) {
    return add(
        name,
        () -> {
          encoder.getSimState().Orientation = orientation;
          return new PhoenixDevices.Cancoder(name, encoder, magnetOffset);
        });
  }

  @Override
  public SimDevices pigeon2(String name, CorePigeon2 gyro) {
    return add(name, () -> new PhoenixDevices.Pigeon2(name, gyro));
  }

  @Override
  public SimDevices pdh(String name, PowerDistribution pdh) {
    return add(name, () -> new PdhDevice(name, pdh));
  }
}
