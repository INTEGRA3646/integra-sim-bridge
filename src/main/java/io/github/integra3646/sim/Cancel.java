package io.github.integra3646.sim;

import java.util.concurrent.CancellationException;

/** Tells the bridge thread to end. It asks before every call into HAL, Phoenix or robot code. */
final class Cancel {
  private volatile boolean cancelled;

  void set() {
    cancelled = true;
  }

  boolean isSet() {
    return cancelled;
  }

  /** Ends the bridge thread if it was cancelled. */
  void check() {
    if (cancelled) {
      throw new CancellationException();
    }
  }
}
