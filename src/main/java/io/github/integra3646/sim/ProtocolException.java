package io.github.integra3646.sim;

import java.io.IOException;

/** The other side sent something this protocol does not allow. The connection cannot continue. */
final class ProtocolException extends IOException {
  ProtocolException(String message) {
    super(message);
  }
}
