# Bridge protocol, version 2

The simulator and the robot program run on the same computer. The simulator is the TCP server on
`127.0.0.1:3646` and must not listen on any other address. The bridge is the client. The environment
variable `INTEGRA_SIM_PORT` of the robot program changes the port.

Driver Station data, OpModes and joysticks are not part of this protocol. They use
[WPILib's WebSocket extension](https://github.com/wpilibsuite/allwpilib/blob/v2027.1-1.0-beta/simulation/halsim_ws_core/doc/hardware_ws_api.md).

## Order of messages

```
bridge                                    simulator
  | ---- HELLO: versions, devices ----------> |
  | <--- WELCOME: which devices match ------- |   or REFUSE: reason, then close
  | <--- STATE seq=1 ------------------------ |
  | ---- COMMAND seq=1 ---------------------> |
  | <--- STATE seq=2 ------------------------ |   500 times per second
```

- The simulator sets the pace. The bridge answers every STATE with one COMMAND at once.
- The simulator does not have to wait for the answer before the next step. It should stop sending
  while more than a few STATEs are unanswered, so that nothing piles up.
- The bridge accepts at most 1000 STATEs per second. After a pause up to 50 may come at once. It
  disconnects a simulator that sends more.
- The simulator has to read the COMMANDs. If one cannot be sent for 100 ms, the bridge hangs up.
- **No COMMAND for 100 ms:** the simulator sets all motors to 0 V and stops all servos.
- **No STATE for 100 ms:** the bridge sets all velocities, gyro rates and channel currents to 0 and
  keeps the positions. After 1000 ms it closes the connection.
- After any loss the bridge tries again every 250 ms, and every 2 s after a refusal.

## One program on both ways

Two robot programs on one computer compete for the port of the WebSocket extension, so the one that is
connected here need not be the one that answers there. The bridge therefore chooses a number for every
run of the program, sends it in HELLO and creates the simulated device `integra-sim-bridge` with the
output value `program`. The WebSocket extension shows that as

```json
{"type": "SimDevice", "device": "integra-sim-bridge", "data": {"<program": 42}}
```

A simulator should not enable a program that shows another number there, or none.

## Message format

All numbers are little-endian. `f64` is an IEEE 754 double. A `str` is a `u16` byte count followed by
UTF-8 text without a terminator.

Every message starts with 12 bytes:

| Offset | Type | Content |
|---|---|---|
| 0 | u8[4] | `49 53 49 4d` ("ISIM") |
| 4 | u16 | protocol version: 2 |
| 6 | u8 | message type |
| 7 | u8 | 0 |
| 8 | u32 | payload length in bytes, at most 32768 |

This header and the REFUSE message stay the same in every future version, so that a mismatch can
always be explained.

### 1 HELLO, bridge to simulator

| Type | Content |
|---|---|
| str | WPILib version, for example `2027.1-1.0-beta` (at most 64 bytes, like all names) |
| str | Phoenix 6 version, for example `27.0.0-beta-1` |
| str | version of this library |
| u32 | number of this run of the program, 0 if it could not be shown to WPILib |
| u16 | number of devices, at most 128 |
| per device | u8 kind, u8 CAN ID, str name |

Kinds: 1 TalonFX, 2 CANcoder, 3 Pigeon 2, 4 PDH, 5 servo. A servo on a PWM port gives the number of
the port as its CAN ID, one on a servo hub that of the hub.

The names of the drivetrain are fixed. `fl`, `fr`, `bl` and `br` are the swerve modules front left, front
right, back left and back right:

| Name | Kind | Device |
|---|---|---|
| `fl_drive`, `fr_drive`, `bl_drive`, `br_drive` | TalonFX | drive motors |
| `fl_steer`, `fr_steer`, `bl_steer`, `br_steer` | TalonFX | steering motors |
| `fl_abs`, `fr_abs`, `bl_abs`, `br_abs` | CANcoder | absolute angle of the modules |
| `imu` | Pigeon 2 | gyro |
| `pdh` | PDH | power distribution hub |

Every other motor and servo belongs to a mechanism. Its name is the one it has in the robot description of
the simulator. Several motors may turn the same joint; each of them is a device.

### 2 WELCOME, simulator to bridge

| Type | Content |
|---|---|
| str | name and version of the simulator |
| u16 | number of devices, same as in HELLO |
| per device | u8 result: 0 matched, 1 unknown name, 2 name belongs to another kind; u8 motor model |
| u16 | number of devices the simulator has but HELLO did not list |
| per missing device | u8 kind, str name |

Motor model: 1 Kraken X60, 2 Kraken X44, 0 for other devices and unknown motors. Phoenix calculates
its current limits with a motor model of its own, a Kraken X60 by default. If the simulator uses another
motor, a limited motor gets the wrong voltage: a Kraken X44 that should brake is driven on and a swerve
module spins without end. So the bridge tells Phoenix which motor the simulator calculates with.

Devices that do not match are reported on both sides but do not end the connection. A robot can
have a mechanism that the simulator does not model yet. A motor or servo that the code does not list stays
in neutral as long as the program is connected; nothing else may move it.

### 3 REFUSE, simulator to bridge

| Type | Content |
|---|---|
| str | reason, readable for students, at most 1024 bytes |

Sent instead of WELCOME for a wrong protocol, WPILib or Phoenix version.

### 4 STATE, simulator to bridge

| Type | Content |
|---|---|
| u32 | sequence number |
| f64 | Systemcore input voltage, V |
| per HELLO device, in that order | its block from the table below |

| Kind | Block | Bytes |
|---|---|---|
| TalonFX | rotor position, rotor velocity, supply voltage | 24 |
| CANcoder | position, velocity, supply voltage | 24 |
| Pigeon 2 | yaw, pitch, roll, rate X, rate Y, rate Z, supply voltage | 56 |
| PDH | bus voltage, total current, current of channels 0 to 23 | 208 |
| Servo | nothing: a servo tells nobody where it is | 0 |

Unmatched devices keep their block; the bridge ignores its content. NaN, infinity and anything beyond
±1e9 make the whole message invalid.

### 5 COMMAND, bridge to simulator

| Type | Content |
|---|---|
| u32 | sequence number of the STATE this answers |
| u8 | bit 0: robot program enabled |
| per TalonFX and servo in HELLO, in that order | TalonFX: f64 motor voltage, u8 output state. Servo: f64 width of its pulses in µs, 0 for none, at most 20000 |

Output state and what the simulator has to do with it:

| State | Meaning | Physics |
|---|---|---|
| 0 | driven | apply the motor voltage |
| 1 | brake | winding shorted: stator current -back-EMF / resistance, supply current 0 |
| 2 | coast | winding open: stator current 0 and supply current 0 |
| 255 | unknown | like brake, the motor voltage is 0 |

A servo without pulses is in neutral. With pulses it goes to the position they stand for and holds it with
the force it has; the robot description says which position belongs to which width. In reality that control
is inside the servo, so it is the simulator's.

Coast is not a voltage. Driving the motor with its own back-EMF is not the same: the battery voltage
limits it, and it would carry current.

## Units and signs

This is the only place where they are defined. `SignTest` checks every row against the real Phoenix 6
and WPILib simulation.

| Value | Unit | Side | Positive direction |
|---|---|---|---|
| Motor voltage | V at the motor terminals, after Phoenix's own current limits | rotor | moves the mechanism in its positive direction |
| Rotor position | rotations, continuous, not wrapped | rotor, before the gearbox | same as motor voltage |
| Rotor velocity | rotations per second (not rad/s) | rotor | same as motor voltage |
| TalonFX, CANcoder and Pigeon supply voltage | V at the device; Phoenix raises less than 4 V to 4 V | - | - |
| CANcoder position | rotations of the module without any magnet offset, 0 when the wheel points forward | mechanism | counter-clockwise seen from above |
| CANcoder velocity | rotations per second | mechanism | same as position |
| Yaw | degrees, continuous, not wrapped | robot | counter-clockwise seen from above |
| Pitch | degrees, -90 to 90 | robot | nose down (right-handed about +Y, left) |
| Roll | degrees | robot | left side up (right-handed about +X, forward) |
| Rate X, Y, Z | degrees per second, about the robot's axes projected so that Z is vertical | robot | right-handed |
| PDH channel current | A drawn from the battery by that channel (supply, not stator) | - | out of the PDH |
| PDH total current | A | - | out of the battery |
| Bus voltage, Systemcore input voltage | V | - | - |

**Mechanism direction.** Drive: the wheel rolls the robot forward. Steering: the module turns
counter-clockwise seen from above. Joints: the direction of `axis` in `robot.sim.json`.

**Mounting.** Phoenix works in the direction of the device itself. `ChassisReference` in
`talonFX(name, motor, orientation)` converts between the two in both directions. It says how the
motor is mounted and is independent of the `Inverted` setting in the code:

| Motor on the robot | `Inverted` in code | Orientation | Forward in code is |
|---|---|---|---|
| turns counter-clockwise for forward | `CounterClockwise_Positive` | `CounterClockwise_Positive` | forward |
| turns clockwise for forward | `Clockwise_Positive` | `Clockwise_Positive` | forward |
| turns clockwise for forward | `CounterClockwise_Positive` (mistake) | `Clockwise_Positive` | backward, as on the real robot |

**Encoders.** `cancoder(name, encoder, orientation, magnetOffset)` works the same way. With the
`MagnetOffset` of the code the encoder reads 0 for a wheel that points forward, however it is mounted
and whatever its `SensorDirection` is. If mounting and direction disagree, it counts backward, as on the
real robot.

**Jumps.** Phoenix adds up changes of position, so `setPosition` and `setYaw` in robot code keep
working. A yaw change of more than half a turn between two messages is taken the short way round.

**Currents.** Phoenix works out the stator and supply current of a TalonFX by itself, from the voltage, the
rotor velocity and its motor model. It has no input for them. The PDH channels carry the simulator's own.

**Too little voltage.** A controller that has switched off for lack of voltage gives its motor nothing in the
simulator, whatever the code asks for. Phoenix has no input for that state: the code sees the low supply
voltage, but no fault.

**Total current.** WPILib's simulated `getTotalCurrent()` adds up the 24 channels and has no input of
its own. A load that is on no channel is therefore missing there. The simulator should put the load of
Systemcore and radio on a channel.

**REV Servo Hub.** The bridge reads its channels from the simulated device `Servo Hub [bus,id]` that REVLib
gives to WPILib (`Channel 0 Pulse Width`, `Channel 0 Enabled`, `Channel 0 Powered`). Tried with REVLib
2027.0.0-beta-1. There `ServoHubSim.setDeviceVoltage` fails with a NullPointerException, and `getPulseWidth()`
and `isEnabled()` of `ServoChannel` return other values than those that were set. The voltage of the hub is
therefore not simulated.

**Not simulated by Phoenix 27.0.0-beta-1:** the quaternion and gravity vector of the Pigeon 2.
`getRotation3d()` stays at zero; `getYaw()`, `getPitch()`, `getRoll()` and `getRotation2d()` work.

## Examples

The tests of both sides use exactly these bytes.

HELLO with versions `1.0`, `2.0`, `3.0`, run 42, TalonFX `fl_drive` on CAN ID 5, Pigeon 2 `imu` on 10 and
servo `flap` on 3:

```
4953494d 0200 01 00 30000000
0300 312e30  0300 322e30  0300 332e30  2a000000  0300
01 05 0800 666c5f6472697665
03 0a 0300 696d75
05 03 0400 666c6170
```

WELCOME from `sim`: the first device matched and is a Kraken X44, the second is unknown, the third
matched, PDH `pdh` is missing in the code:

```
4953494d 0200 02 00 15000000
0300 73696d  0300 00 02 01 00 00 00  0100 04 0300 706468
```

REFUSE with the reason `no`:

```
4953494d 0200 03 00 04000000
0200 6e6f
```

STATE 7 at 12 V; motor at 1.5 rotations, -2 rotations per second, 11.5 V; gyro at yaw 90, pitch 2,
roll -3, rates 0, 0, 30, 12 V:

```
4953494d 0200 04 00 5c000000
07000000 0000000000002840
000000000000f83f 00000000000000c0 0000000000002740
0000000000805640 0000000000000040 00000000000008c0
0000000000000000 0000000000000000 0000000000003e40 0000000000002840
```

COMMAND 7: enabled, -6 V, brake, pulses of 1500 µs:

```
4953494d 0200 05 00 16000000
07000000 01 00000000000018c0 01 0000000000709740
```
