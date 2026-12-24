package io.github.integra3646.sim;

import java.io.IOException;
import java.net.SocketTimeoutException;
import java.nio.ByteBuffer;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleConsumer;

/**
 * The bridge thread. It answers every STATE of the simulator with a COMMAND, so the simulator sets
 * the pace. Everything here happens on one daemon thread; the robot program never waits for it.
 */
final class Bridge {
  /** After this long without a STATE the sensors report no motion. */
  static final int SILENT_MS = 100;

  /** After this long without a STATE the connection is given up. */
  static final int LOST_MS = 1000;

  private static final int HANDSHAKE_MS = 2000;
  private static final int RETRY_MS = 250;
  private static final int REFUSED_RETRY_MS = 2000;
  private static final long REPEAT_NS = 30_000_000_000L;

  record Versions(String wpilib, String phoenix, String bridge) {}

  /** The simulator explained why it does not accept this robot program. */
  private static final class RefusedException extends IOException {
    RefusedException(String reason) {
      super(reason);
    }
  }

  private final int port;
  private final Versions versions;
  private final List<? extends Device> devices;
  private final BooleanSupplier enabled;
  private final DoubleConsumer inputVoltage;
  private final Consumer<String> log;
  private final Map<String, Long> reported = new HashMap<>();
  private final Thread thread;
  private volatile boolean closed;
  private volatile Connection connection;

  Bridge(
      int port,
      Versions versions,
      List<? extends Device> devices,
      BooleanSupplier enabled,
      DoubleConsumer inputVoltage,
      Consumer<String> log) {
    this.port = port;
    this.versions = versions;
    this.devices = List.copyOf(devices);
    this.enabled = enabled;
    this.inputVoltage = inputVoltage;
    this.log = log;
    thread = new Thread(this::run, "integra-sim-bridge");
    thread.setDaemon(true);
  }

  void start() {
    thread.start();
  }

  private void run() {
    report("waiting for the simulator on 127.0.0.1:" + port);
    try {
      devices.forEach(Device::prepare);
    } catch (RuntimeException | LinkageError e) {
      report("a device could not be prepared: " + e);
    }
    while (!closed) {
      int pause = RETRY_MS;
      try (Connection link = new Connection(port)) {
        connection = link;
        boolean[] matched = handshake(link);
        try {
          exchange(link, matched);
        } catch (IOException e) {
          if (!closed) {
            report("connection lost (" + why(e) + "), trying to reconnect");
          }
        }
      } catch (RefusedException e) {
        report("the simulator refused the connection:\n  " + e.getMessage().replace("\n", "\n  "));
        pause = REFUSED_RETRY_MS;
      } catch (ProtocolException e) {
        report("cannot talk to the program on port " + port + ": " + e.getMessage());
        pause = REFUSED_RETRY_MS;
      } catch (IOException e) {
        // Nobody is listening yet. This is normal while the simulator is closed.
      } catch (RuntimeException | LinkageError e) {
        report("internal error, trying again: " + e);
        pause = REFUSED_RETRY_MS;
      }
      try {
        Thread.sleep(pause);
      } catch (InterruptedException e) {
        return;
      }
    }
  }

  private boolean[] handshake(Connection link) throws IOException {
    link.write(
        Protocol.hello(versions.wpilib(), versions.phoenix(), versions.bridge(), devices));
    Connection.Message answer;
    try {
      answer = link.read(HANDSHAKE_MS);
    } catch (SocketTimeoutException e) {
      throw new ProtocolException("no answer to the handshake");
    }
    if (answer.header().type() == Protocol.REFUSE) {
      throw new RefusedException(Protocol.reason(answer.payload()));
    }
    requireVersionAndType(answer.header(), Protocol.WELCOME);
    Protocol.Welcome welcome = Protocol.welcome(answer.payload(), devices.size());
    report(summary(welcome));
    boolean[] matched = new boolean[devices.size()];
    for (int i = 0; i < matched.length; i++) {
      matched[i] = welcome.results()[i] == Protocol.MATCHED;
      if (matched[i]) {
        devices.get(i).model(welcome.models()[i]);
      }
    }
    return matched;
  }

  private void exchange(Connection link, boolean[] matched) throws IOException {
    int stateBytes = Protocol.stateBytes(devices);
    ByteBuffer reply = Protocol.buffer(Protocol.commandBytes(devices));
    boolean moving = true;
    long last = System.nanoTime();
    try {
      while (true) {
        Connection.Message message;
        try {
          message = link.read(SILENT_MS);
        } catch (SocketTimeoutException e) {
          if (moving) {
            stop(matched);
            moving = false;
          }
          if (System.nanoTime() - last > LOST_MS * 1_000_000L) {
            throw new IOException("the simulator went silent", e);
          }
          continue;
        }
        if (message.header().type() == Protocol.REFUSE) {
          throw new IOException(Protocol.reason(message.payload()));
        }
        requireVersionAndType(message.header(), Protocol.STATE);
        ByteBuffer state = message.payload();
        Protocol.checkState(state, stateBytes);
        last = System.nanoTime();
        moving = true;
        int seq = state.getInt();
        inputVoltage.accept(state.getDouble());
        for (int i = 0; i < matched.length; i++) {
          Device device = devices.get(i);
          int next = state.position() + device.kind().stateBytes;
          if (matched[i]) {
            device.apply(state);
          }
          state.position(next);
        }
        Protocol.command(reply, seq, enabled.getAsBoolean(), devices);
        link.write(reply);
      }
    } finally {
      if (moving) {
        stop(matched);
      }
    }
  }

  private void stop(boolean[] matched) {
    for (int i = 0; i < matched.length; i++) {
      if (matched[i]) {
        devices.get(i).stop();
      }
    }
  }

  private static void requireVersionAndType(Protocol.Header header, byte type)
      throws ProtocolException {
    if (header.version() != Protocol.VERSION) {
      throw new ProtocolException("the simulator uses bridge protocol " + header.version()
          + ", this library uses " + Protocol.VERSION + "; update the older one");
    }
    if (header.type() != type) {
      throw new ProtocolException("unexpected message type " + header.type());
    }
  }

  private String summary(Protocol.Welcome welcome) {
    int count = 0;
    StringBuilder problems = new StringBuilder();
    for (int i = 0; i < devices.size(); i++) {
      byte result = welcome.results()[i];
      if (result == Protocol.MATCHED) {
        count++;
      } else {
        Device device = devices.get(i);
        problems.append("\n  ").append(device.kind().label).append(" \"").append(device.name())
            .append("\": ").append(Protocol.describe(result));
      }
    }
    for (Protocol.Missing missing : welcome.missing()) {
      problems.append("\n  ").append(DeviceKind.labelOf(missing.kind())).append(" \"")
          .append(missing.name()).append("\": in robot.sim.json, but not in the robot code");
    }
    return "connected to " + welcome.simulator() + ", " + count + " of " + devices.size()
        + " devices matched" + problems;
  }

  /** Prints a message, but not the same one again and again while reconnecting. */
  private void report(String message) {
    long now = System.nanoTime();
    reported.values().removeIf(time -> now - time > REPEAT_NS);
    if (reported.putIfAbsent(message, now) == null) {
      log.accept(message);
    }
  }

  private static String why(IOException e) {
    return e.getMessage() == null ? e.getClass().getSimpleName() : e.getMessage();
  }

  /** For tests. The robot program never closes the bridge; the thread ends with the process. */
  void close() throws InterruptedException {
    closed = true;
    thread.interrupt();
    Connection link = connection;
    if (link != null) {
      try {
        link.close();
      } catch (IOException e) {
        // Already gone.
      }
    }
    thread.join(5000);
  }
}
