package frc.lib.subsystems.real;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.RecordingMotorIO;
import frc.lib.subsystems.SubsystemUnit;
import frc.lib.subsystems.real.MultiMotorRollerSubsystem.MotorConfig;
import java.io.File;
import java.net.URLClassLoader;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.networktables.NetworkTableInstance;

class RollerTuningTest {
  @Test
  void persistedAndSubsequentDashboardEditsReachEveryMotor(@TempDir Path directory)
      throws Exception {
    // Logger's pinned version starts a static final Thread once. Isolate its actual lifecycle
    // so this test neither consumes nor changes the shared JUnit worker's logger state.
    var output = directory.resolve("robot-output.txt");
    var process =
        new ProcessBuilder(
                Path.of(System.getProperty("java.home"), "bin", "java").toString(),
                "-Djava.library.path=" + System.getProperty("java.library.path"),
                "-cp",
                runtimeClasspath(),
                Lifecycle.class.getName())
            .directory(directory.toFile())
            .redirectErrorStream(true)
            .redirectOutput(output.toFile())
            .start();
    try {
      assertTrue(process.waitFor(20, TimeUnit.SECONDS), "Robot lifecycle exceeded 20 seconds");
      String log = Files.readString(output);
      assertEquals(0, process.exitValue(), log);
      assertTrue(log.contains("ROLLER_TUNING_LIFECYCLE_PASSED"), log);
    } finally {
      if (process.isAlive()) {
        process.destroyForcibly();
        assertTrue(process.waitFor(5, TimeUnit.SECONDS), "Unable to terminate robot test process");
      }
    }
  }

  private static String runtimeClasspath() throws Exception {
    var entries = new LinkedHashSet<String>();
    for (String entry : System.getProperty("java.class.path").split(File.pathSeparator)) {
      entries.add(Path.of(entry).toAbsolutePath().toString());
    }
    // Gradle exposes test dependencies through its context loader, outside java.class.path.
    for (ClassLoader loader = Thread.currentThread().getContextClassLoader();
        loader != null;
        loader = loader.getParent()) {
      if (loader instanceof URLClassLoader urls) {
        for (var url : urls.getURLs()) entries.add(Path.of(url.toURI()).toString());
      }
    }
    return String.join(File.pathSeparator, entries);
  }

  /** Separate JVM entry point for the real native LoggedRobot loop. */
  public static class Lifecycle extends LoggedRobot {
    private static final String NAME = "RollerDashboardLifecycle";
    private final List<RecordingMotorIO> motors = new ArrayList<>();
    private final MultiMotorRollerSubsystem roller;
    private int cycles;

    public Lifecycle() {
      // This value exists before construction, as when a dashboard restores a saved gain.
      NetworkTableInstance.getDefault().getEntry("/Tuning/" + NAME + "/kP").setDouble(9);
      var first = config(1, 2);
      var second = config(2, 4);
      roller =
          new MultiMotorRollerSubsystem(
              NAME,
              List.of(new MotorConfig("First", first), new MotorConfig("Second", second)),
              config -> {
                var motor = new RecordingMotorIO();
                motors.add(motor);
                return motor;
              },
              40,
              5);
      Logger.start();
    }

    @Override
    public void robotPeriodic() {
      cycles++;
      assertTrue(cycles <= 3, "Robot failed to terminate after its bounded lifecycle");
      roller.periodic();
      int expectedUpdates = cycles == 1 ? 1 : 2;
      double expectedGain = cycles == 1 ? 9 : 11;
      for (var motor : motors) {
        assertEquals(expectedUpdates, motor.gainUpdates.size(), "cycle " + cycles);
        assertEquals(expectedGain, motor.gainUpdates.getLast().kP, 1e-9);
      }
      if (cycles == 1) {
        NetworkTableInstance.getDefault().getEntry("/Tuning/" + NAME + "/kP").setDouble(11);
      } else if (cycles == 3) {
        endCompetition();
      }
    }

    @Override
    public void close() {
      CommandScheduler.getInstance().unregisterSubsystem(roller);
      super.close();
    }

    private static ServoMotorSubsystemConfig config(int id, double gain) {
      var config = new ServoMotorSubsystemConfig();
      config.talonCANID = new CANDeviceId(id, "roller-dashboard-test");
      config.unit = SubsystemUnit.RADIANS;
      config.unitToRotorRatio = 2 * Math.PI;
      config.fxConfig.Slot0.kP = gain;
      return config;
    }

    public static void main(String[] args) {
      assertTrue(HAL.initialize());
      try (var robot = new Lifecycle()) {
        robot.startCompetition();
        assertEquals(3, robot.cycles);
      } finally {
        Logger.end();
        NetworkTableInstance.getDefault().stopServer();
      }
      System.out.println("ROLLER_TUNING_LIFECYCLE_PASSED");
    }
  }
}
