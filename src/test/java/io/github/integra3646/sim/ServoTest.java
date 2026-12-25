package io.github.integra3646.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.discrete.PWM;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.SimBoolean;
import org.wpilib.hardware.hal.SimDevice;
import org.wpilib.hardware.hal.SimInt;
import org.wpilib.simulation.SimDeviceSim;

class ServoTest {
  @BeforeAll
  static void start() {
    HAL.initialize();
  }

  private static double pulse(Device servo) {
    var out = Protocol.buffer(servo.kind().commandBytes);
    servo.command(out, new Cancel());
    assertEquals(0, out.remaining());
    return out.flip().getDouble();
  }

  @Test
  void aServoOnAPwmPortGivesItsPulses() {
    try (PWM output = new PWM(1)) {
      Device servo = ServoDevice.pwm("flap", output);
      assertEquals(1, servo.canId());
      output.setPulseTimeMicroseconds(1700);
      assertEquals(1700, pulse(servo));
      output.setDisabled();
      assertEquals(0, pulse(servo));
    }
  }

  /** Stands in for REVLib, with the names and types that 2027.0.0-beta-1 uses. */
  @Test
  void aServoHubIsReadFromItsSimulatedDevice() {
    try (SimDevice hub = SimDevice.create("Servo Hub [0,3]")) {
      SimInt width = hub.createInt("Channel 2 Pulse Width", SimDevice.Direction.OUTPUT, 1500);
      SimBoolean enabled =
          hub.createBoolean("Channel 2 Enabled", SimDevice.Direction.OUTPUT, false);
      SimBoolean powered = hub.createBoolean("Channel 2 Powered", SimDevice.Direction.OUTPUT, true);
      Device servo = ServoDevice.hub("flap", CANPort.CAN_S0, 3, 2);
      assertEquals(3, servo.canId());
      assertEquals(0, pulse(servo));
      enabled.set(true);
      width.set(1933);
      assertEquals(1933, pulse(servo));
      powered.set(false);
      assertEquals(0, pulse(servo));
    }
  }

  @Test
  void aHubThatIsNotThereIsNamed() {
    assertThrows(
        IllegalStateException.class, () -> ServoDevice.hub("flap", CANPort.CAN_S1, 9, 0));
    assertThrows(
        IllegalArgumentException.class, () -> ServoDevice.hub("flap", CANPort.CAN_S0, 3, 6));
  }

  @Test
  void theProgramShowsItsNumberToWpilib() {
    int id = ProgramId.get();
    assertNotEquals(0, id);
    assertEquals(id, ProgramId.get());
    assertEquals(id, new SimDeviceSim(ProgramId.DEVICE).getInt(ProgramId.VALUE).get());
  }
}
