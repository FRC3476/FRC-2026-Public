package first.lib.util;

import static first.config.ConfigConstants.logLoopTimes;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import org.littletonrobotics.junction.Logger;

/**
 * Utility class for measuring and logging execution time of robot periodic methods. integrates with AdvantageKit Logger
 * for data recording.
 */
public class LoopTimingLogger {
  private static final long NOT_STARTED = -1L;
  private static final long EXPECTED_LOOP_TIME_US = 5000;
  private static final long LOOP_OVERRUN_THRESHOLD_US = 2 * EXPECTED_LOOP_TIME_US;

  private static final String ERROR_KEY = "LoopTiming/Error";
  private static final String MAX_KEY = "LoopTiming/RobotPeriodic/MaxLoopUs";
  private static final String OVERRUN_KEY = "LoopTiming/RobotPeriodic/LoopOverrun";
  private static final String UTIL_KEY = "LoopTiming/RobotPeriodic/LoopUtilizationPercent";

  /** Per-name state: the log key is built once, start time is a primitive (no boxing). */
  private static final class Timing {
    final String key;
    long startNanos = NOT_STARTED;

    Timing(String name) {
      this.key = "LoopTiming/" + name + "Us";
    }
  }

  // Not thread-safe; assumes all calls come from the robot main thread.
  private static final Map<String, Timing> timings = new HashMap<>();
  private static int mismatchCount = 0;
  private static long maxLoopTime = 0;
  private static boolean hasLoopOverrun = false;

  private LoopTimingLogger() {
    throw new UnsupportedOperationException("This is a utility class and cannot be instantiated");
  }

  public static void startTiming(String methodName) {
    if (!logLoopTimes)
      return;

    Timing t = timings.computeIfAbsent(methodName, Timing::new); // allocates only the first time
    if (t.startNanos != NOT_STARTED) {
      mismatchCount++;
      Logger.recordOutput(ERROR_KEY, "startTiming called twice without endTiming for: " + methodName);
    }
    t.startNanos = System.nanoTime();
  }

  public static void endTiming(String methodName) {
    if (!logLoopTimes)
      return;

    long now = System.nanoTime();
    Timing t = timings.get(methodName);
    if (t == null || t.startNanos == NOT_STARTED) {
      mismatchCount++;
      Logger.recordOutput(ERROR_KEY, "endTiming called without startTiming for: " + methodName);
      return;
    }

    long durationUs = (now - t.startNanos) / 1000;
    t.startNanos = NOT_STARTED;
    Logger.recordOutput(t.key, durationUs);

    if (methodName.equals("RobotPeriodic")) {
      maxLoopTime = Math.max(maxLoopTime, durationUs);
      hasLoopOverrun = durationUs > LOOP_OVERRUN_THRESHOLD_US;
      Logger.recordOutput(MAX_KEY, maxLoopTime);
      Logger.recordOutput(OVERRUN_KEY, hasLoopOverrun);
      Logger.recordOutput(UTIL_KEY, (double) durationUs / EXPECTED_LOOP_TIME_US * 100.0);
    }
  }

  // ---- existing getters unchanged ----

  // ---- test support ----

  /** Names that were started but never ended. */
  public static List<String> getUnfinishedTimings() {
    List<String> open = new ArrayList<>();
    for (Map.Entry<String, Timing> e : timings.entrySet()) {
      if (e.getValue().startNanos != NOT_STARTED)
        open.add(e.getKey());
    }
    return open;
  }

  /** Count of end-without-start and start-twice events since the last reset. */
  public static int getMismatchCount() {
    return mismatchCount;
  }

  public static void clearAllTimings() {
    timings.clear();
    mismatchCount = 0;
  }

  /** Names that have been started at least once since the last clearAllTimings(). */
  public static Set<String> getTimedNames() {
    return new HashSet<>(timings.keySet());
  }
}
