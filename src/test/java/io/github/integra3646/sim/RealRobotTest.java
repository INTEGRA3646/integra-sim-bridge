package io.github.integra3646.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.concurrent.TimeUnit;
import java.util.regex.MatchResult;
import java.util.regex.Pattern;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

/**
 * Runs the real library in a Java process whose HAL says "Systemcore". Only the two public classes
 * are on its class path, so touching anything meant for simulation would fail.
 */
class RealRobotTest {
  private static final Pattern NETWORK = Pattern.compile("(java\\.net|sun\\.nio\\.ch)\\.\\w*Socket\\w* ");

  @TempDir Path folder;

  /** A HAL that fails instead of answering must not reach the robot program either. */
  @ParameterizedTest
  @ValueSource(strings = {"systemcore", "unlinked", "uninitialized"})
  void startDoesNothingOnARealRobot(String hal) throws Exception {
    String pkg = "io/github/integra3646/sim/";
    Path classes = Files.createDirectories(folder.resolve("bridge/" + pkg));
    for (String name : List.of("IntegraSim.class", "SimDevices.class")) {
      Files.copy(Path.of(System.getProperty("bridge.classes"), pkg, name), classes.resolve(name));
    }
    Path loaded = folder.resolve("loaded.txt");
    Path output = folder.resolve("output.txt");
    String classPath =
        String.join(
            File.pathSeparator,
            System.getProperty("realrobot.classes"),
            folder.resolve("bridge").toString(),
            withoutLibraryClasses(System.getProperty("java.class.path")));
    Process process =
        new ProcessBuilder(
                Path.of(System.getProperty("java.home"), "bin", "java").toString(),
                "-Xlog:class+load:file=\"" + loaded + "\"",
                "-Dhal=" + hal,
                "-cp",
                classPath,
                "realrobot.Main")
            .redirectErrorStream(true)
            .redirectOutput(output.toFile())
            .start();
    assertTrue(process.waitFor(30, TimeUnit.SECONDS));
    assertEquals("unchanged", Files.readString(output).strip());
    assertEquals(0, process.exitValue());

    String log = Files.readString(loaded);
    assertTrue(log.contains("io.github.integra3646.sim.IntegraSim "));
    assertTrue(log.contains("org.wpilib.framework.RobotBase "), "the real RobotBase must decide");
    assertFalse(log.contains("com.ctre."), "Phoenix was loaded");
    List<String> network = NETWORK.matcher(log).results().map(MatchResult::group).toList();
    assertEquals(List.of(), network, "network classes were loaded");
  }

  private static String withoutLibraryClasses(String classPath) {
    Path own = Path.of(System.getProperty("bridge.classes")).toAbsolutePath();
    return String.join(
        File.pathSeparator,
        List.of(classPath.split(File.pathSeparator)).stream()
            .filter(entry -> !Path.of(entry).toAbsolutePath().equals(own))
            .toList());
  }
}
