package org.wpilib.hardware.hal;

/** Replaces WPILib's class in RealRobotTest: the HAL of a Systemcore, or a broken one. */
public final class HALUtil {
  public static final int RUNTIME_SYSTEMCORE = 0;
  public static final int RUNTIME_SIMULATION = 1;

  private HALUtil() {}

  public static int getHALRuntimeType() {
    return switch (System.getProperty("hal")) {
      case "systemcore" -> RUNTIME_SYSTEMCORE;
      case "unlinked" -> throw new UnsatisfiedLinkError("no wpiHaljni");
      default -> throw new IllegalStateException("the HAL is not initialized");
    };
  }
}
