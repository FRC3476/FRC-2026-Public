package first.robot.bench;

import first.robot.bench.OrangeSwerveBench.Options;
import first.robot.bench.OrangeSwerveBench.Stats;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.time.LocalDateTime;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.framework.RobotBase;
import org.wpilib.framework.TimedRobot;
import org.wpilib.networktables.BooleanEntry;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.IntegerEntry;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringArrayPublisher;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.system.Filesystem;
import org.wpilib.system.Threads;

/**
 * A robot program that only times OrangeSwerve's control step ({@link OrangeSwerveBench}). It constructs no motors,
 * sensors or CAN buses, so it is safe to deploy to any SystemCore, including one on another robot: it never talks to
 * that robot's devices. Enabling it does nothing. Deploy with {@code ./gradlew deploy -PorangeSwerveBench}; see
 * docs/orangeSwerveTesting.md, "Timing on a SystemCore".
 *
 * <p>
 * It runs the bench once at boot, then again whenever {@code /OrangeSwerveBench/Run} is set true. The bench thread runs
 * at real-time priority 99 and, when paced, steps at 250 Hz, as the drivetrain's odometry thread does on the robot
 * ({@code DriveIOHardware}). Results go to the console, to NetworkTables under {@code /OrangeSwerveBench/}, and are
 * appended to {@code orangeswerve-bench.txt} in the operating directory ({@code /home/systemcore} on the robot).
 */
public final class BenchRobot extends TimedRobot {
  private static final String FILE = "orangeswerve-bench.txt";

  private final BooleanEntry run;
  private final BooleanEntry paced;
  private final IntegerEntry reps;
  private final StringPublisher status;
  private final StringArrayPublisher lines;
  private final DoubleArrayPublisher all; // mean, p50, p90, p99, max (ms), overruns

  private volatile Thread worker;
  private volatile String statusText = "idle";

  public BenchRobot() {
    NetworkTable t = NetworkTableInstance.getDefault().getTable("OrangeSwerveBench");
    run = t.getBooleanTopic("Run").getEntry(false);
    paced = t.getBooleanTopic("Paced").getEntry(true);
    reps = t.getIntegerTopic("Reps").getEntry(3);
    status = t.getStringTopic("Status").publish();
    lines = t.getStringArrayTopic("Results").publish();
    all = t.getDoubleArrayTopic("AllMsMeanP50P90P99MaxOverruns").publish();
    run.set(false);
    paced.set(true);
    reps.set(3);
    start(new Options(3, true)); // once at boot, so a deploy alone produces a result
  }

  @Override
  public void robotPeriodic() {
    status.set(statusText);
    if (run.get()) {
      run.set(false);
      if (worker == null)
        start(new Options((int) Math.max(1, reps.get()), paced.get()));
    }
  }

  @Override
  public void disabledPeriodic() {} // nothing to do; overridden to silence TimedRobot's "Override me!" prints

  @Override
  public void simulationPeriodic() {}

  private synchronized void start(Options opt) {
    Thread th = new Thread(() -> benchmark(opt), "OrangeSwerveBench");
    th.setDaemon(true);
    worker = th;
    th.start();
  }

  private void benchmark(Options opt) {
    try {
      // The return value isn't trustworthy: on a SystemCore it returned true while the HAL reported the change failed.
      // Read the priority back instead.
      String rt;
      try {
        Threads.setCurrentThreadPriority(99);
        int p = Threads.getCurrentThreadPriority();
        rt = p == 99 ? "99" : "not set (is " + p + ")";
      } catch (RuntimeException e) {
        rt = "not set (" + e.getMessage() + ")";
      }
      var bench = new OrangeSwerveBench();
      int cycles = OrangeSwerveBench.scenarios().stream().mapToInt(OrangeSwerveBench.Scenario::cycles).sum();
      List<Stats> stats = bench.runAll(opt, null, pass -> statusText = pass == 0
          ? "warming up (unpaced)"
          : String.format("pass %d of %d%s", pass, opt.reps(), opt.paced() ? String.format(" (~%.0f s each)",
              cycles * OrangeSwerveBench.DT) : ""));

      List<String> out = new ArrayList<>();
      out.add(String.format("BENCH %s | %s, %d cycles x %d reps, %s, RT priority %s | %s %s, %d cores, java %s",
          LocalDateTime.now().withNano(0), RobotBase.isReal() ? "SystemCore" : "sim", cycles, opt.reps(),
          opt.paced() ? "paced 250 Hz" : "unpaced", rt, System.getProperty("os.arch"),
          System.getProperty("os.name"), Runtime.getRuntime().availableProcessors(),
          System.getProperty("java.version")));
      for (Stats s : stats)
        out.add(s.line());
      out.forEach(System.out::println);
      lines.set(out.toArray(String[]::new));
      Stats a = stats.get(stats.size() - 1);
      all.set(new double[] {a.mean(), a.p50(), a.p90(), a.p99(), a.max(), a.overruns()});

      Path file = Filesystem.getOperatingDirectory().toPath().resolve(FILE);
      try {
        out.add("");
        Files.write(file, out, StandardOpenOption.CREATE, StandardOpenOption.APPEND);
        statusText = String.format("done: ALL mean %.3f, p99 %.3f, max %.3f ms (appended to %s)", a.mean(), a.p99(),
            a.max(), file);
      } catch (IOException e) {
        statusText = String.format("done: ALL mean %.3f, p99 %.3f, max %.3f ms (couldn't write %s: %s)", a.mean(),
            a.p99(), a.max(), file, e);
      }
    } catch (Throwable e) {
      statusText = "failed: " + e;
      e.printStackTrace();
    } finally {
      worker = null;
    }
  }
}
