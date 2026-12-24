# Bridge protocol, version 1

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
- **No COMMAND for 100 ms:** the simulator sets all motors to 0 V.
- **No STATE for 100 ms:** the bridge sets all velocities, gyro rates and channel currents to 0 and
  keeps the positions. After 1000 ms it closes the connection.
- After any loss the bridge tries again every 250 ms, and every 2 s after a refusal.

## Message format

All numbers are little-endian. `f64` is an IEEE 754 double. A `str` is a `u16` byte count followed by
UTF-8 text without a terminator.

Every message starts with 12 bytes:

| Offset | Type | Content |
|---|---|---|
| 0 | u8[4] | `49 53 49 4d` ("ISIM") |
| 4 | u16 | protocol version: 1 |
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
| u16 | number of devices, at most 128 |
| per device | u8 kind, u8 CAN ID, str name |

Kinds: 1 TalonFX, 2 CANcoder, 3 Pigeon 2, 4 PDH. The names are fixed. `fl`, `fr`, `bl` and `br` are the
swerve modules front left, front right, back left and back right:

| Name | Kind | Device |
|---|---|---|
| `fl_drive`, `fr_drive`, `bl_drive`, `br_drive` | TalonFX | drive motors |
| `fl_steer`, `fr_steer`, `bl_steer`, `br_steer` | TalonFX | steering motors |
| `fl_abs`, `fr_abs`, `bl_abs`, `br_abs` | CANcoder | absolute angle of the modules |
| `imu` | Pigeon 2 | gyro |
| `pdh` | PDH | power distribution hub |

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
have a mechanism that the simulator does not model yet.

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

Unmatched devices keep their block; the bridge ignores its content. NaN, infinity and anything beyond
±1e9 make the whole message invalid.

### 5 COMMAND, bridge to simulator

| Type | Content |
|---|---|
| u32 | sequence number of the STATE this answers |
| u8 | bit 0: robot program enabled |
| per TalonFX in HELLO, in that order | f64 motor voltage, u8 output state |

Output state and what the simulator has to do with it:

| State | Meaning | Physics |
|---|---|---|
| 0 | driven | apply the motor voltage |
| 1 | brake | winding shorted: stator current -back-EMF / resistance, supply current 0 |
| 2 | coast | winding open: stator current 0 and supply current 0 |
| 255 | unknown | like brake, the motor voltage is 0 |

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

**Total current.** WPILib's simulated `getTotalCurrent()` adds up the 24 channels and has no input of
its own. A load that is on no channel is therefore missing there. The simulator should put the load of
Systemcore and radio on a channel.

**Not simulated by Phoenix 27.0.0-beta-1:** the quaternion and gravity vector of the Pigeon 2.
`getRotation3d()` stays at zero; `getYaw()`, `getPitch()`, `getRoll()` and `getRotation2d()` work.

## Examples

The tests of both sides use exactly these bytes.

HELLO with versions `1.0`, `2.0`, `3.0`, TalonFX `fl_drive` on CAN ID 5 and Pigeon 2 `imu` on 10:

```
4953494d 0100 01 00 24000000
0300 312e30  0300 322e30  0300 332e30  0200
01 05 0800 666c5f6472697665
03 0a 0300 696d75
```

WELCOME from `sim`: the first device matched and is a Kraken X44, the second is
unknown, PDH `pdh` is missing in the code:

```
4953494d 0100 02 00 13000000
0300 73696d  0200 00 02 01 00  0100 04 0300 706468
```

REFUSE with the reason `no`:

```
4953494d 0100 03 00 04000000
0200 6e6f
```

STATE 7 at 12 V; motor at 1.5 rotations, -2 rotations per second, 11.5 V; gyro at yaw 90, pitch 2,
roll -3, rates 0, 0, 30, 12 V:

```
4953494d 0100 04 00 5c000000
07000000 0000000000002840
000000000000f83f 00000000000000c0 0000000000002740
0000000000805640 0000000000000040 00000000000008c0
0000000000000000 0000000000000000 0000000000003e40 0000000000002840
```

COMMAND 7: enabled, -6 V, brake:

```
4953494d 0100 05 00 0e000000
07000000 01 00000000000018c0 01
```
