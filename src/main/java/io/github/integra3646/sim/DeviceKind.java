package io.github.integra3646.sim;

/** Device types on the wire, with the size of their blocks. See docs/PROTOCOL.md. */
enum DeviceKind {
  TALON_FX(1, "talonFX", 3 * Double.BYTES, Double.BYTES + 1),
  CANCODER(2, "cancoder", 3 * Double.BYTES, 0),
  PIGEON2(3, "pigeon2", 7 * Double.BYTES, 0),
  PDH(4, "pdh", (2 + DeviceKind.PDH_CHANNELS) * Double.BYTES, 0),
  /** Tells nobody where it is, so the simulator has nothing to send. */
  SERVO(5, "servo", 0, Double.BYTES);

  static final int PDH_CHANNELS = 24;

  final byte id;
  final String label;
  final int stateBytes;
  final int commandBytes;

  DeviceKind(int id, String label, int stateBytes, int commandBytes) {
    this.id = (byte) id;
    this.label = label;
    this.stateBytes = stateBytes;
    this.commandBytes = commandBytes;
  }

  static String labelOf(byte id) {
    for (DeviceKind kind : values()) {
      if (kind.id == id) {
        return kind.label;
      }
    }
    return "type " + (id & 0xFF);
  }
}
