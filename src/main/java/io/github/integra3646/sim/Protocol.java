package io.github.integra3646.sim;

import java.nio.BufferUnderflowException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

/** Message layouts. docs/PROTOCOL.md is the specification; both change together. */
final class Protocol {
  /** The bytes "ISIM". */
  static final int MAGIC = 0x4D495349;

  static final int VERSION = 2;
  static final int HEADER_BYTES = 12;

  static final byte HELLO = 1;
  static final byte WELCOME = 2;
  static final byte REFUSE = 3;
  static final byte STATE = 4;
  static final byte COMMAND = 5;

  static final int MAX_DEVICES = 128;
  static final int MAX_NAME_BYTES = 64;
  static final int MAX_REASON_BYTES = 1024;
  static final int MAX_PAYLOAD_BYTES = 32 * 1024;

  /** No real quantity gets near this. Beyond it the sender is broken. */
  static final double MAX_VALUE = 1e9;

  static final byte MATCHED = 0;
  static final byte UNKNOWN_NAME = 1;
  static final byte WRONG_KIND = 2;

  record Header(int version, byte type, int length) {}

  static final byte KRAKEN_X60 = 1;
  static final byte KRAKEN_X44 = 2;

  record Missing(byte kind, String name) {}

  /**
   * {@code results} and {@code models} have one entry per HELLO device, {@code missing} lists what
   * the code lacks.
   */
  record Welcome(String simulator, byte[] results, byte[] models, List<Missing> missing) {}

  private Protocol() {}

  static ByteBuffer buffer(int bytes) {
    return ByteBuffer.allocate(bytes).order(ByteOrder.LITTLE_ENDIAN);
  }

  // -- writing ---------------------------------------------------------------------------------

  static ByteBuffer hello(
      String wpilib,
      String phoenix,
      String bridge,
      int program,
      List<? extends Device> devices) {
    ByteBuffer out = begin(HELLO, MAX_PAYLOAD_BYTES);
    putString(out, wpilib, MAX_NAME_BYTES);
    putString(out, phoenix, MAX_NAME_BYTES);
    putString(out, bridge, MAX_NAME_BYTES);
    out.putInt(program);
    out.putShort((short) devices.size());
    for (Device device : devices) {
      out.put(device.kind().id).put((byte) device.canId());
      putString(out, device.name(), MAX_NAME_BYTES);
    }
    return finish(out);
  }

  /** Writes a COMMAND into {@code out}, which must fit {@link #commandBytes}. */
  static void command(
      ByteBuffer out, int seq, boolean enabled, List<? extends Device> devices, Cancel cancel) {
    out.clear();
    putHeader(out, COMMAND);
    out.putInt(seq).put((byte) (enabled ? 1 : 0));
    for (Device device : devices) {
      device.command(out, cancel);
    }
    finish(out);
  }

  static int commandBytes(List<? extends Device> devices) {
    return HEADER_BYTES + 5 + devices.stream().mapToInt(d -> d.kind().commandBytes).sum();
  }

  static ByteBuffer begin(byte type, int payloadBytes) {
    ByteBuffer out = buffer(HEADER_BYTES + payloadBytes);
    putHeader(out, type);
    return out;
  }

  static ByteBuffer finish(ByteBuffer out) {
    out.putInt(8, out.position() - HEADER_BYTES);
    return out.flip();
  }

  static void putString(ByteBuffer out, String text, int maxBytes) {
    byte[] bytes = text.getBytes(StandardCharsets.UTF_8);
    if (bytes.length > maxBytes) {
      throw new IllegalArgumentException("text is longer than " + maxBytes + " bytes: " + text);
    }
    out.putShort((short) bytes.length).put(bytes);
  }

  private static void putHeader(ByteBuffer out, byte type) {
    out.putInt(MAGIC).putShort((short) VERSION).put(type).put((byte) 0).putInt(0);
  }

  // -- reading ---------------------------------------------------------------------------------

  static Header header(ByteBuffer in) throws ProtocolException {
    if (in.getInt() != MAGIC) {
      throw new ProtocolException("the program on this port does not speak the bridge protocol");
    }
    int version = Short.toUnsignedInt(in.getShort());
    byte type = in.get();
    in.get();
    int length = in.getInt();
    if (length < 0 || length > MAX_PAYLOAD_BYTES) {
      throw new ProtocolException("message length " + Integer.toUnsignedString(length)
          + " is over the limit");
    }
    return new Header(version, type, length);
  }

  static String reason(ByteBuffer in) throws ProtocolException {
    try {
      return readable(getString(in, MAX_REASON_BYTES));
    } catch (BufferUnderflowException e) {
      throw new ProtocolException("REFUSE message is too short");
    }
  }

  static Welcome welcome(ByteBuffer in, int deviceCount) throws ProtocolException {
    try {
      String simulator = readable(getString(in, MAX_NAME_BYTES));
      int count = Short.toUnsignedInt(in.getShort());
      if (count != deviceCount) {
        throw new ProtocolException(
            "WELCOME answers " + count + " devices, HELLO had " + deviceCount);
      }
      byte[] results = new byte[count];
      byte[] models = new byte[count];
      for (int i = 0; i < count; i++) {
        results[i] = in.get();
        models[i] = in.get();
      }
      int missingCount = Short.toUnsignedInt(in.getShort());
      List<Missing> missing = new ArrayList<>();
      for (int i = 0; i < missingCount; i++) {
        missing.add(new Missing(in.get(), readable(getString(in, MAX_NAME_BYTES))));
      }
      if (in.hasRemaining()) {
        throw new ProtocolException("WELCOME message is too long");
      }
      return new Welcome(simulator, results, models, missing);
    } catch (BufferUnderflowException e) {
      throw new ProtocolException("WELCOME message is too short");
    }
  }

  static int stateBytes(List<? extends Device> devices) {
    return 4 + Double.BYTES + devices.stream().mapToInt(d -> d.kind().stateBytes).sum();
  }

  /** Checks a whole STATE payload before any device sees a part of it. */
  static void checkState(ByteBuffer in, int expectedBytes) throws ProtocolException {
    if (in.remaining() != expectedBytes) {
      throw new ProtocolException(
          "STATE has " + in.remaining() + " bytes, expected " + expectedBytes);
    }
    for (int at = in.position() + 4; at < in.limit(); at += Double.BYTES) {
      // Written so that NaN fails too.
      if (!(Math.abs(in.getDouble(at)) <= MAX_VALUE)) {
        throw new ProtocolException("STATE contains an impossible number: " + in.getDouble(at));
      }
    }
  }

  private static String getString(ByteBuffer in, int maxBytes) throws ProtocolException {
    int length = Short.toUnsignedInt(in.getShort());
    if (length > maxBytes) {
      throw new ProtocolException("text length " + length + " is over the limit " + maxBytes);
    }
    byte[] bytes = new byte[length];
    in.get(bytes);
    return new String(bytes, StandardCharsets.UTF_8);
  }

  /** Text from the network goes to the console: keep line breaks, drop other control codes. */
  private static String readable(String text) {
    int[] kept = text.codePoints().filter(c -> c == '\n' || !Character.isISOControl(c)).toArray();
    return new String(kept, 0, kept.length);
  }

  static String describe(byte result) {
    return switch (result) {
      case UNKNOWN_NAME -> "the simulator has no device with this name";
      case WRONG_KIND -> "the simulator has a different kind of device under this name";
      default -> "not accepted (code " + (result & 0xFF) + ")";
    };
  }
}
