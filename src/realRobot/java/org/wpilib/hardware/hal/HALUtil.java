package org.wpilib.hardware.hal;

/** Replaces WPILib's class in RealRobotTest and answers like the HAL of a Systemcore. */
public final class HALUtil {
  public static final int RUNTIME_SYSTEMCORE = 0;
  public static final int RUNTIME_SIMULATION = 1;

  private HALUtil() {}

  public static int getHALRuntimeType() {
    return RUNTIME_SYSTEMCORE;
  }
}
