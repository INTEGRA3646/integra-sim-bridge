package io.github.integra3646.sim;

import com.ctre.phoenix6.hardware.core.CoreCANcoder;
import com.ctre.phoenix6.hardware.core.CorePigeon2;
import com.ctre.phoenix6.hardware.core.CoreTalonFX;
import com.ctre.phoenix6.sim.ChassisReference;
import org.wpilib.hardware.power.PowerDistribution;

/**
 * The devices to connect to the simulator. The names are fixed, for example {@code fl_drive},
 * {@code fl_steer}, {@code fl_abs}, {@code imu} and {@code pdh}; docs/PROTOCOL.md lists them all.
 *
 * <p>In the simulator a positive motor voltage moves the mechanism in its positive direction: a
 * drive wheel forward, a swerve module counter-clockwise seen from above. A motor or encoder that
 * is mounted the other way around needs {@link ChassisReference#Clockwise_Positive}. That describes
 * how the part is mounted, not the inversion configured in code, so a wrong inversion shows up as a
 * robot that drives the wrong way.
 */
public interface SimDevices {
  /** Adds a motor. Uses the orientation already set on {@code motor.getSimState()}. */
  SimDevices talonFX(String name, CoreTalonFX motor);

  /** Adds a motor and sets how it is mounted. */
  SimDevices talonFX(String name, CoreTalonFX motor, ChassisReference orientation);

  /** Adds an encoder. Uses the orientation and offset already set on its {@code getSimState()}. */
  SimDevices cancoder(String name, CoreCANcoder encoder);

  /**
   * Adds an encoder and sets how it is mounted.
   *
   * @param magnetOffset the {@code MagnetOffset} the robot code configures, in rotations. The
   *     simulator sends 0 for a wheel that points forward; with this offset the encoder reads 0
   *     there too. Configure the encoder before {@link IntegraSim#start}: the bridge reads its
   *     {@code SensorDirection} once.
   */
  SimDevices cancoder(
      String name, CoreCANcoder encoder, ChassisReference orientation, double magnetOffset);

  /** Adds a gyro. */
  SimDevices pigeon2(String name, CorePigeon2 gyro);

  /** Adds the power distribution hub. */
  SimDevices pdh(String name, PowerDistribution pdh);
}
