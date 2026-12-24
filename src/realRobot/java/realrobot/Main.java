package realrobot;

import io.github.integra3646.sim.IntegraSim;
import java.util.Set;

/** Fails if IntegraSim.start calls the robot's code or leaves a thread behind. */
public final class Main {
  private Main() {}

  public static void main(String[] args) throws Exception {
    Set<Thread> before = Thread.getAllStackTraces().keySet();
    IntegraSim bridge =
        IntegraSim.start(
            sim -> {
              throw new AssertionError("the device list was requested");
            });
    Thread.sleep(300);
    bridge.close();
    Set<Thread> after = Thread.getAllStackTraces().keySet();
    System.out.println(after.equals(before) ? "unchanged" : before + " became " + after);
  }
}
