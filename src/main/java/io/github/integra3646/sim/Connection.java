package io.github.integra3646.sim;

import java.io.Closeable;
import java.io.EOFException;
import java.io.IOException;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.SocketTimeoutException;
import java.net.StandardSocketOptions;
import java.nio.ByteBuffer;
import java.nio.channels.SelectionKey;
import java.nio.channels.Selector;
import java.nio.channels.SocketChannel;

/**
 * Splits the TCP stream into messages. Nothing waits longer than its deadline, neither reading nor
 * writing. A read timeout in the middle of a message loses nothing.
 */
final class Connection implements Closeable {
  private static final int CONNECT_TIMEOUT_MS = 1000;

  /** A simulator that leaves our small answers unread for this long is stuck. */
  private static final int WRITE_TIMEOUT_MS = 100;

  record Message(Protocol.Header header, ByteBuffer payload) {}

  private final SocketChannel channel;
  private final Selector selector;
  private final SelectionKey key;
  private final ByteBuffer received =
      Protocol.buffer(Protocol.HEADER_BYTES + Protocol.MAX_PAYLOAD_BYTES);
  private Protocol.Header header;

  Connection(int port) throws IOException {
    InetAddress loopback = InetAddress.getByAddress(new byte[] {127, 0, 0, 1});
    selector = Selector.open();
    channel = SocketChannel.open();
    try {
      channel.setOption(StandardSocketOptions.TCP_NODELAY, true);
      channel.socket().connect(new InetSocketAddress(loopback, port), CONNECT_TIMEOUT_MS);
      channel.configureBlocking(false);
      key = channel.register(selector, SelectionKey.OP_READ);
    } catch (IOException e) {
      close();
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
    received.limit(bytes);
    while (received.hasRemaining()) {
      int count = channel.read(received);
      if (count < 0) {
        throw new EOFException("the simulator closed the connection");
      }
      if (count == 0) {
        await(SelectionKey.OP_READ, deadline);
      }
    }
  }

  void write(ByteBuffer message) throws IOException {
    long deadline = System.nanoTime() + WRITE_TIMEOUT_MS * 1_000_000L;
    while (message.hasRemaining()) {
      if (channel.write(message) == 0) {
        try {
          await(SelectionKey.OP_WRITE, deadline);
        } catch (SocketTimeoutException e) {
          throw new IOException("the simulator does not read our answers", e);
        }
      }
    }
  }

  private void await(int operation, long deadline) throws IOException {
    long left = (deadline - System.nanoTime()) / 1_000_000;
    if (left <= 0) {
      throw new SocketTimeoutException();
    }
    key.interestOps(operation);
    selector.select(left);
    selector.selectedKeys().clear();
  }

  /** Any thread may call this; it ends a wait in the thread that uses the connection. */
  @Override
  public void close() throws IOException {
    channel.close();
    selector.close();
  }
}
