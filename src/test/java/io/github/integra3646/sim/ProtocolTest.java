package io.github.integra3646.sim;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.ByteBuffer;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.HexFormat;
import java.util.List;
import org.junit.jupiter.api.Test;

/** The byte strings here are the examples in docs/PROTOCOL.md. The Python side tests them too. */
class ProtocolTest {
  static final String HELLO =
      "4953494d 0200 01 00 30000000 0300 312e30 0300 322e30 0300 332e30 2a000000 0300"
          + " 01 05 0800 666c5f6472697665 03 0a 0300 696d75 05 03 0400 666c6170";
  static final String WELCOME =
      "4953494d 0200 02 00 15000000 0300 73696d 0300 00 02 01 00 00 00 0100 04 0300 706468";
  static final String REFUSE = "4953494d 0200 03 00 04000000 0200 6e6f";
  static final String COMMAND =
      "4953494d 0200 05 00 16000000 07000000 01 00000000000018c0 01 0000000000709740";
  static final String STATE =
      "4953494d 0200 04 00 5c000000 07000000 0000000000002840"
          + " 000000000000f83f 00000000000000c0 0000000000002740"
          + " 0000000000805640 0000000000000040 00000000000008c0"
          + " 0000000000000000 0000000000000000 0000000000003e40 0000000000002840";

  private final FakeDevice drive = new FakeDevice(DeviceKind.TALON_FX, "fl_drive", 5);
  private final FakeDevice imu = new FakeDevice(DeviceKind.PIGEON2, "imu", 10);
  private final FakeDevice flap = new FakeDevice(DeviceKind.SERVO, "flap", 3);
  private final List<FakeDevice> devices = List.of(drive, imu, flap);

  static byte[] hex(String text) {
    return HexFormat.of().parseHex(text.replace(" ", ""));
  }

  private static byte[] bytes(ByteBuffer message) {
    byte[] out = new byte[message.remaining()];
    message.get(out);
    return out;
  }

  private static ByteBuffer payload(String text) {
    ByteBuffer all = Protocol.buffer(4096).put(hex(text)).flip();
    return all.position(Protocol.HEADER_BYTES).slice().order(all.order());
  }

  private static ByteBuffer state(double value) {
    ByteBuffer out = Protocol.buffer(20).putInt(1).putDouble(12).putDouble(value);
    return out.flip();
  }

  @Test
  void writesTheDocumentedHello() {
    assertArrayEquals(hex(HELLO), bytes(Protocol.hello("1.0", "2.0", "3.0", 42, devices)));
  }

  @Test
  void writesTheDocumentedCommand() {
    drive.volts = -6;
    ByteBuffer out = Protocol.buffer(Protocol.commandBytes(devices));
    Protocol.command(out, 7, true, devices, new Cancel());
    assertArrayEquals(hex(COMMAND), bytes(out));
  }

  @Test
  void readsTheDocumentedWelcome() throws Exception {
    Protocol.Welcome welcome = Protocol.welcome(payload(WELCOME), 3);
    assertEquals("sim", welcome.simulator());
    assertArrayEquals(new byte[] {Protocol.MATCHED, Protocol.UNKNOWN_NAME, Protocol.MATCHED}, welcome.results());
    assertArrayEquals(new byte[] {Protocol.KRAKEN_X44, 0, 0}, welcome.models());
    assertEquals(List.of(new Protocol.Missing(DeviceKind.PDH.id, "pdh")), welcome.missing());
  }

  @Test
  void readsTheDocumentedRefusalAndState() throws Exception {
    assertEquals("no", Protocol.reason(payload(REFUSE)));
    ByteBuffer state = payload(STATE);
    Protocol.checkState(state, Protocol.stateBytes(devices));
    assertEquals(7, state.getInt());
    assertEquals(12.0, state.getDouble());
    drive.apply(state, new Cancel());
    imu.apply(state, new Cancel());
    assertArrayEquals(new double[] {1.5, -2, 11.5}, drive.state);
    assertArrayEquals(new double[] {90, 2, -3, 0, 0, 30, 12}, imu.state);
  }

  @Test
  void exampleHeadersAnnounceTheirLength() throws Exception {
    for (String example : List.of(HELLO, WELCOME, REFUSE, STATE, COMMAND)) {
      byte[] bytes = hex(example);
      Protocol.Header header = Protocol.header(Protocol.buffer(4096).put(bytes).flip());
      assertEquals(bytes.length - Protocol.HEADER_BYTES, header.length(), example);
      assertEquals(Protocol.VERSION, header.version());
    }
  }

  @Test
  void documentShowsTheSameBytes() throws Exception {
    String document = Files.readString(Path.of("docs/PROTOCOL.md")).replaceAll("\\s+", "");
    for (String example : List.of(HELLO, WELCOME, REFUSE, STATE, COMMAND)) {
      assertTrue(document.contains(example.replace(" ", "")), example);
    }
  }

  @Test
  void refusesForeignAndOversizedMessages() {
    ByteBuffer http = Protocol.buffer(12).put("HTTP/1.1 400".getBytes()).flip();
    assertThrows(ProtocolException.class, () -> Protocol.header(http));
    for (int length : new int[] {Protocol.MAX_PAYLOAD_BYTES + 1, -1, Integer.MAX_VALUE}) {
      ByteBuffer header = Protocol.buffer(12).putInt(Protocol.MAGIC).putInt(0).putInt(length);
      assertThrows(ProtocolException.class, () -> Protocol.header(header.flip()));
    }
  }

  @Test
  void refusesWrongSizesAndImpossibleNumbers() throws Exception {
    Protocol.checkState(state(-3.5), 20);
    assertThrows(ProtocolException.class, () -> Protocol.checkState(state(1), 28));
    for (double bad : new double[] {Double.NaN, Double.POSITIVE_INFINITY, -1e10}) {
      assertThrows(ProtocolException.class, () -> Protocol.checkState(state(bad), 20));
    }
  }

  @Test
  void refusesCutOffHandshakes() {
    byte[] welcome = hex(WELCOME);
    for (int length = 0; length < welcome.length - Protocol.HEADER_BYTES; length++) {
      ByteBuffer cut = payload(WELCOME).limit(length);
      assertThrows(ProtocolException.class, () -> Protocol.welcome(cut, 3), "length " + length);
    }
    assertThrows(ProtocolException.class, () -> Protocol.welcome(payload(WELCOME), 2));
  }

  @Test
  void largestStateFitsTheLimit() {
    FakeDevice pdh = new FakeDevice(DeviceKind.PDH, "pdh", 1);
    List<FakeDevice> most = java.util.Collections.nCopies(Protocol.MAX_DEVICES, pdh);
    assertTrue(Protocol.stateBytes(most) <= Protocol.MAX_PAYLOAD_BYTES);
  }
}
