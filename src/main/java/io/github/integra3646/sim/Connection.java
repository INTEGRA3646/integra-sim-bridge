package io.github.integra3646.sim;

import java.io.Closeable;
import java.io.EOFException;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.net.SocketTimeoutException;
import java.nio.ByteBuffer;

/** Splits the TCP stream into messages. A read timeout in the middle of a message loses nothing. */
final class Connection implements Closeable {
  private static final int CONNECT_TIMEOUT_MS = 1000;

  record Message(Protocol.Header header, ByteBuffer payload) {}

  private final Socket socket;
  private final InputStream in;
  private final OutputStream out;
  private final ByteBuffer received =
      Protocol.buffer(Protocol.HEADER_BYTES + Protocol.MAX_PAYLOAD_BYTES);
  private Protocol.Header header;

  @SuppressWarnings("resource") // closed by close(), or here when connecting fails
  Connection(int port) throws IOException {
    socket = new Socket();
    try {
      InetAddress loopback = InetAddress.getByAddress(new byte[] {127, 0, 0, 1});
      socket.setTcpNoDelay(true);
      socket.connect(new InetSocketAddress(loopback, port), CONNECT_TIMEOUT_MS);
      in = socket.getInputStream();
      out = socket.getOutputStream();
    } catch (IOException e) {
      socket.close();
      throw e;
    }
  }

  /**
   * Waits for the next message. The payload is only valid until the next call.
   *
   * @throws SocketTimeoutException if it is not complete in time; calling again continues
   */
  Message read(int timeoutMs) throws IOException {
    long deadline = System.nanoTime() + timeoutMs * 1_000_000L;
    if (header == null) {
      fill(Protocol.HEADER_BYTES, deadline);
      header = Protocol.header(received.flip());
      received.clear();
    }
    fill(header.length(), deadline);
    Message message = new Message(header, received.flip().slice().order(received.order()));
    received.clear();
    header = null;
    return message;
  }

  private void fill(int bytes, long deadline) throws IOException {
    while (received.position() < bytes) {
      long left = (deadline - System.nanoTime()) / 1_000_000;
      if (left <= 0) {
        throw new SocketTimeoutException();
      }
      socket.setSoTimeout((int) left);
      int count = in.read(received.array(), received.position(), bytes - received.position());
      if (count < 0) {
        throw new EOFException("the simulator closed the connection");
      }
      received.position(received.position() + count);
    }
  }

  void write(ByteBuffer message) throws IOException {
    out.write(message.array(), 0, message.limit());
  }

  @Override
  public void close() throws IOException {
    socket.close();
  }
}
