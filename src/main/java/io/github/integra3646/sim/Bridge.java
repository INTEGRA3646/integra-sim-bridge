package io.github.integra3646.sim;

import java.io.IOException;
import java.net.SocketTimeoutException;
import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.CancellationException;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleConsumer;

/**
 * The bridge thread. It answers every STATE of the simulator with a COMMAND, so the simulator sets
 * the pace. Everything here happens on one daemon thread; the robot program never waits for it.
 *
 * <p>Ending it has two separate parts. {@link #cancel} only leaves a note, which the thread reads
 * before every step. Waiting until it has ended is up to whoever needs that: {@link #close} for a
 * limited time, and the thread of a following bridge for as long as it takes.
 */
final class Bridge {
  /** After this long without a STATE the sensors report no motion. */
  static final int SILENT_MS = 100;

  /** After this long without a STATE the connection is given up. */
  static final int LOST_MS = 1000;

  /**
   * More than any simulator needs. One that sends faster is disconnected: it would keep HAL and
   * Phoenix busy, and what waits in the TCP buffers would look like a living simulator later.
   */
  private static final int MAX_STATES_PER_S = 1000;

  /** This many may arrive at once, after a hiccup of either side. */
  private static final int BURST = 50;

  /** All devices together have this long to answer before the bridge starts without them. */
  private static final int PREPARE_MS = 3000;

  private static final double PREPARE_TRY_S = 0.5;
  private static final int CLOSE_MS = 1000;
  private static final int HANDSHAKE_MS = 2000;
  private static final int RETRY_MS = 250;
  private static final int REFUSED_RETRY_MS = 2000;
  private static final long REPEAT_NS = 30_000_000_000L;

  /** {@code program} is what {@link ProgramId} shows, 0 without it. */
  record Versions(String wpilib, String phoenix, String bridge, int program) {}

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
  private final Cancel cancel = new Cancel();
  private final CountDownLatch ended = new CountDownLatch(1);
  private volatile Connection connection;
  private Bridge previous;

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

  /** Starts the thread. It touches nothing until {@code previous}, which may be null, has ended. */
  void start(Bridge previous) {
    this.previous = previous;
    thread.start();
  }

  private void run() {
    try {
      waitForPrevious();
      report("waiting for the simulator on 127.0.0.1:" + port);
      try {
        prepare();
      } catch (CancellationException e) {
        throw e;
      } catch (RuntimeException | LinkageError e) {
        report("a device could not be prepared: " + e);
      }
      while (true) {
        cancel.check();
        Thread.sleep(connect());
      }
    } catch (CancellationException | InterruptedException e) {
      // Only cancel() interrupts this thread.
    } finally {
      ended.countDown();
    }
  }

  /** Goes on waiting when cancelled: whoever follows this bridge relies on all before it. */
  private void waitForPrevious() {
    if (previous != null) {
      if (!waitFor(previous.ended, CLOSE_MS)) {
        log.accept("still waiting for the bridge of the robot before this one");
        waitFor(previous.ended, Long.MAX_VALUE);
      }
      previous = null;
    }
  }

  /** Waits even if the thread is interrupted, and leaves the interruption to the caller. */
  private static boolean waitFor(CountDownLatch latch, long ms) {
    boolean interrupted = false;
    long start = System.nanoTime();
    long limit = TimeUnit.MILLISECONDS.toNanos(ms);
    try {
      while (true) {
        try {
          return latch.await(limit - (System.nanoTime() - start), TimeUnit.NANOSECONDS);
        } catch (InterruptedException e) {
          interrupted = true;
        }
      }
    } finally {
      if (interrupted) {
        Thread.currentThread().interrupt();
      }
    }
  }

  /** Talks to the simulator until the connection ends. Returns the pause before the next try. */
  private int connect() {
    try (Connection link = new Connection(port)) {
      connection = link;
      cancel.check(); // cancel() may have come before it could see this connection
      boolean[] matched = handshake(link);
      try {
        exchange(link, matched);
      } catch (IOException e) {
        report("connection lost (" + why(e) + "), trying to reconnect");
      }
      return RETRY_MS;
    } catch (RefusedException e) {
      report("the simulator refused the connection:\n  " + e.getMessage().replace("\n", "\n  "));
    } catch (ProtocolException e) {
      report("cannot talk to the program on port " + port + ": " + e.getMessage());
    } catch (IOException e) {
      return RETRY_MS; // Nobody is listening yet. This is normal while the simulator is closed.
    } catch (CancellationException e) {
      throw e;
    } catch (RuntimeException | LinkageError e) {
      report("internal error, trying again: " + e);
    }
    return REFUSED_RETRY_MS;
  }

  private void prepare() {
    long deadline = System.nanoTime() + PREPARE_MS * 1_000_000L;
    List<Device> waiting = new ArrayList<>(devices);
    while (!waiting.isEmpty() && System.nanoTime() < deadline) {
      waiting.removeIf(
          device -> {
            double left = (deadline - System.nanoTime()) / 1e9;
            return left > 0 && device.prepare(Math.min(left, PREPARE_TRY_S), cancel);
          });
    }
    if (!waiting.isEmpty()) {
      report("no answer from " + String.join(", ", waiting.stream().map(Device::name).toList())
          + "; their neutral mode or offset may be wrong");
    }
  }

  private boolean[] handshake(Connection link) throws IOException {
    link.write(
        Protocol.hello(
            versions.wpilib(),
            versions.phoenix(),
            versions.bridge(),
            versions.program(),
            devices));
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
        devices.get(i).model(welcome.models()[i], cancel);
      }
    }
    return matched;
  }

  private void exchange(Connection link, boolean[] matched) throws IOException {
    int stateBytes = Protocol.stateBytes(devices);
    ByteBuffer reply = Protocol.buffer(Protocol.commandBytes(devices));
    boolean moving = true;
    long last = System.nanoTime();
    long spacing = 1_000_000_000L / MAX_STATES_PER_S;
    long due = last - BURST * spacing; // of the next state, if they came at the highest rate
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
        due = Math.max(due, last - BURST * spacing) + spacing;
        if (due > last) {
          throw new IOException("it sent more than " + MAX_STATES_PER_S + " states per second");
        }
        moving = true;
        int seq = state.getInt();
        cancel.check();
        inputVoltage.accept(state.getDouble());
        for (int i = 0; i < matched.length; i++) {
          Device device = devices.get(i);
          int next = state.position() + device.kind().stateBytes;
          if (matched[i]) {
            device.apply(state, cancel);
          }
          state.position(next);
        }
        cancel.check();
        Protocol.command(reply, seq, enabled.getAsBoolean(), devices, cancel);
        link.write(reply);
      }
    } finally {
      if (moving && !cancel.isSet()) {
        stop(matched);
      }
    }
  }

  private void stop(boolean[] matched) {
    for (int i = 0; i < matched.length; i++) {
      if (matched[i]) {
        devices.get(i).stop(cancel);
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
          .append(missing.name()).append("\": in the simulator, but not in the robot code");
    }
    return "connected to " + welcome.simulator() + ", " + count + " of " + devices.size()
        + " devices matched" + problems;
  }

  /** Prints a message, but not the same one again and again while reconnecting. */
  private void report(String message) {
    cancel.check();
    long now = System.nanoTime();
    reported.values().removeIf(time -> now - time > REPEAT_NS);
    if (reported.putIfAbsent(message, now) == null) {
      log.accept(message);
    }
  }

  private static String why(IOException e) {
    return e.getMessage() == null ? e.getClass().getSimpleName() : e.getMessage();
  }

  /** Tells the thread to end, without waiting. Any thread may call this, also the bridge's own. */
  void cancel() {
    cancel.set();
    thread.interrupt();
    Connection link = connection;
    if (link != null) {
      try {
        link.close();
      } catch (IOException e) {
        // Already gone.
      }
    }
  }

  /**
   * Cancels and waits until no device is touched any more. A call into native code that is stuck
   * cannot be ended; then this returns after a while. Nothing follows that call.
   */
  void close() {
    cancel();
    if (Thread.currentThread() == thread) {
      return; // called back by the bridge itself, which ends as soon as this returns
    }
    waitFor(ended, CLOSE_MS);
  }

  boolean cancelled() {
    return cancel.isSet();
  }

  boolean ended() {
    return ended.getCount() == 0;
  }
}
