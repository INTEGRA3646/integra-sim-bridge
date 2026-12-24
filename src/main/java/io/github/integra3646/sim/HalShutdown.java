package io.github.integra3646.sim;

import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandles;
import java.lang.invoke.MethodType;

/**
 * Runs code in {@code HAL.shutdown()}. WPILib calls that at the end of every robot program, before
 * {@code System.exit()} and so before any JVM shutdown hook. {@code HAL_OnShutdown} is WPILib's own
 * hook for simulation extensions; it has no Java version.
 */
final class HalShutdown {
  private HalShutdown() {}

  /** The action runs once, in the next shutdown. It must not throw. */
  @SuppressWarnings("restricted") // GradleRIO enables native access, Phoenix needs it too
  static void run(Runnable action) throws ReflectiveOperationException {
    Linker linker = Linker.nativeLinker();
    MemorySegment callback =
        linker.upcallStub(
            MethodHandles.lookup()
                .findStatic(
                    HalShutdown.class,
                    "call",
                    MethodType.methodType(void.class, Runnable.class, MemorySegment.class))
                .bindTo(action),
            FunctionDescriptor.ofVoid(ValueLayout.ADDRESS),
            Arena.global());
    // Windows does not look into the libraries that a loaded library depends on.
    MemorySegment register =
        SymbolLookup.loaderLookup()
            .find("HAL_OnShutdown")
            .orElseGet(
                () ->
                    SymbolLookup.libraryLookup(System.mapLibraryName("wpiHal"), Arena.global())
                        .findOrThrow("HAL_OnShutdown"));
    try {
      linker
          .downcallHandle(
              register, FunctionDescriptor.ofVoid(ValueLayout.ADDRESS, ValueLayout.ADDRESS))
          .invokeExact(MemorySegment.NULL, callback);
    } catch (Throwable e) {
      throw new ReflectiveOperationException(e);
    }
  }

  private static void call(Runnable action, MemorySegment unused) {
    try {
      action.run();
    } catch (Throwable e) {
      // An exception must not leave this method: it would end the process inside native code.
      System.err.println("integra-sim-bridge: " + e);
    }
  }
}
