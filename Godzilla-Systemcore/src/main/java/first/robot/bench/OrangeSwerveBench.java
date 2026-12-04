package first.robot.bench;

import first.lib.orangeswerve.SkidDetector;
import first.lib.orangeswerve.SleipnirWrenchAllocator;
import first.lib.orangeswerve.StabilityAwareRequest;
import first.lib.orangeswerve.ThrottledVelocity;
import first.lib.physics.RobotMassModel;
import first.lib.physics.joints.JointState;
import first.robot.generated.GodzillaMassModel;
import first.robot.subsystems.drive.SimTunerConstants;
import first.robot.subsystems.drive.stability.GodzillaStability;
import first.robot.subsystems.drive.stability.GodzillaStability.MechanismStates;
import first.robot.subsystems.endeffector.EndEffectorConstants;
import first.robot.subsystems.superstructure.SuperstructureConstants;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import java.util.function.Consumer;
import java.util.function.DoubleFunction;
import java.util.function.IntConsumer;
import java.util.concurrent.locks.LockSupport;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/**
 * How long OrangeSwerve's control step ({@link StabilityAwareRequest#step}) takes, on a deterministic synthetic robot,
 * with no hardware, no CAN and no robot sim. Shared by {@code OrangeSwerveApplyBenchTest} (desktop) and
 * {@link BenchRobot} (on a SystemCore), so the two print the same table for the same inputs.
 *
 * <p>
 * The synthetic robot: the true velocity follows the command with a 30 ms lag (capped at mu g), the modules turn toward
 * their commanded angle at 15 rad/s (CTRE-style flipping), and the measured module states are the true motion seen
 * through those angles. Scenarios: L4 straight lines (+x, +y, diagonal), L4 circles (R1 fixed, R2 tangent), L4 with the
 * end effector swinging (R1.5 fixed circle), lumped (+x, R1 fixed circle), elevator down (+y). The straight and circle
 * profiles are the same as {@code DriveExperiment.straight} / {@code circle}.
 *
 * <p>
 * Paced mode runs one step every {@link #DT} like the drivetrain's odometry thread (250 Hz) and counts steps that
 * overrun that period; unpaced runs them back to back.
 */
public final class OrangeSwerveBench {
  public static final double DT = 0.004;
  static final double V = 3.65; // DriveConstants.kDriveMaxSpeed, without loading the drivetrain
  static final double PLANT_LAG = 0.03;
  static final double MAX_ACCEL = 11.8;
  static final double STEER_RATE = 15.0;

  /** Near and far end-effector angles for the swing (code radians): L4 scoring and the safe maximum. */
  public static final double EE_NEAR = SuperstructureConstants.L4_AIM_ENDEFFECTOR_ROTATION_RADIANS;
  public static final double EE_FAR = EndEffectorConstants.MAX_SAFE_ANGLE_RADIANS;

  public enum Pose {
    LUMPED, DOWN, L4, L4_SWING
  }

  /** Field-relative (blue-origin) velocity targets over time, from rest, ending at rest. */
  public record Profile(double duration, DoubleFunction<ChassisVelocities> target) {
  }

  public record Scenario(String name, Pose pose, Profile profile) {
    public int cycles() {
      return (int) Math.round(profile.duration() / DT);
    }
  }

  /** One step's outputs, for comparing code versions. */
  public record Cycle(String scenario, int i, double scale, double tipScale, double vx, double vy, double omega,
      double[] forces) {
  }

  /** One scenario's (or all scenarios') timing. Times in ms; alloc in bytes per call (NaN where unavailable). */
  public record Stats(String name, int calls, double mean, double p50, double p90, double p99, double max,
      double allocPerCall, double solvesPerCall, int overruns) {
    public String line() {
      return String.format(
          "BENCH %-24s mean %6.3f  p50 %6.3f  p90 %6.3f  p99 %6.3f  max %6.3f ms | %7.0f B/call | %.2f solves/call"
              + " | %d over %.0f ms",
          name, mean, p50, p90, p99, max, allocPerCall, solvesPerCall, overruns, DT * 1e3);
    }
  }

  /**
   * @param reps measured repetitions of every scenario, after one unpaced warm-up pass for the JIT
   * @param paced one step per {@link #DT} (as the odometry thread) instead of back to back
   */
  public record Options(int reps, boolean paced) {
  }

  public static final Translation2d[] POSITIONS = {
      new Translation2d(SimTunerConstants.FrontLeft.LocationX, SimTunerConstants.FrontLeft.LocationY),
      new Translation2d(SimTunerConstants.FrontRight.LocationX, SimTunerConstants.FrontRight.LocationY),
      new Translation2d(SimTunerConstants.BackLeft.LocationX, SimTunerConstants.BackLeft.LocationY),
      new Translation2d(SimTunerConstants.BackRight.LocationX, SimTunerConstants.BackRight.LocationY)};

  private final GodzillaMassModel.Model full = GodzillaMassModel.build();
  private final RobotMassModel lumped = GodzillaStability.lumpedChassisModel();
  private final StabilityAwareRequest.WheelGeometry wheels = GodzillaStability.wheelGeometry(POSITIONS,
      SimTunerConstants.FrontLeft);
  private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(POSITIONS);
  private final AllocCounter alloc = AllocCounter.create();

  public static List<Scenario> scenarios() {
    return List.of(
        new Scenario("L4 straight +x", Pose.L4, straight(0, V)),
        new Scenario("L4 straight +y", Pose.L4, straight(Math.PI / 2, V)),
        new Scenario("L4 straight +x+y", Pose.L4, straight(Math.PI / 4, V)),
        new Scenario("L4 circle R1 fixed", Pose.L4, circle(1.0, V, false, true)),
        new Scenario("L4 circle R2 tangent", Pose.L4, circle(2.0, V, true, true)),
        new Scenario("L4 swing circle R1.5", Pose.L4_SWING, circle(1.5, V, false, true)),
        new Scenario("lumped straight +x", Pose.LUMPED, straight(0, V)),
        new Scenario("lumped circle R1 fixed", Pose.LUMPED, circle(1.0, V, false, true)),
        new Scenario("down straight +y", Pose.DOWN, straight(Math.PI / 2, V)));
  }

  /** Straight line: step to speed v along direction (rad, field), hold, step to 0 at 2.5 s, settle to 5 s. */
  public static Profile straight(double directionRad, double v) {
    final double tStop = 2.5;
    return new Profile(5.0, t -> {
      double s = t < tStop ? v : 0.0;
      return new ChassisVelocities(s * Math.cos(directionRad), s * Math.sin(directionRad), 0.0);
    });
  }

  /**
   * Circle of radius R at speed v from rest: speed ramps over 1 s along the circle, 1.5 laps, then stop and settle 2 s.
   * Counter-clockwise starts along +y. Fixed heading (omega 0) or tangent heading (omega = v/R).
   */
  public static Profile circle(double radius, double v, boolean tangentHeading, boolean ccw) {
    final double ramp = 1.0;
    final double laps = 1.5;
    final double dir = ccw ? 1.0 : -1.0;
    final double rampDist = 0.5 * v * ramp;
    final double tEnd = ramp + (laps * 2 * Math.PI * radius - rampDist) / v;
    return new Profile(tEnd + 2.0, t -> {
      double s = t < 0 || t >= tEnd ? 0.0 : t < ramp ? v * t / ramp : v;
      double dist = t < ramp ? 0.5 * v * t * t / ramp : rampDist + v * (Math.min(t, tEnd) - ramp);
      double phi = dir * dist / radius;
      double omega = tangentHeading ? dir * s / radius : 0.0;
      return new ChassisVelocities(dir * s * -Math.sin(phi), dir * s * Math.cos(phi), omega);
    });
  }

  /** End-effector angle, rate and acceleration: triangular moves between near and far every second (56 rad/s^2). */
  static double[] swing(double t) {
    double a = 56.0, d = EE_FAR - EE_NEAR;
    int k = (int) Math.floor(t);
    double tau = t - k, half = Math.sqrt(Math.abs(d) / a);
    double from = k % 2 == 0 ? EE_NEAR : EE_FAR, sign = k % 2 == 0 ? 1 : -1;
    double q, qd, qdd;
    if (tau < half) {
      q = from + sign * 0.5 * a * tau * tau;
      qd = sign * a * tau;
      qdd = sign * a;
    } else if (tau < 2 * half) {
      double r = 2 * half - tau;
      q = from + sign * (Math.abs(d) - 0.5 * a * r * r);
      qd = sign * a * r;
      qdd = -sign * a;
    } else {
      q = from + sign * Math.abs(d);
      qd = 0;
      qdd = 0;
    }
    return new double[] {q, qd, qdd};
  }

  Map<RobotMassModel.Node, JointState> joints(Pose pose, double t) {
    if (pose == Pose.LUMPED)
      return Map.of();
    MechanismStates s = MechanismStates.STOWED;
    if (pose == Pose.DOWN)
      return GodzillaStability.jointStates(full, s);
    double[] ee = pose == Pose.L4_SWING ? swing(t) : new double[] {EE_NEAR, 0, 0};
    return GodzillaStability.jointStates(full, new MechanismStates(1.41, 0, 0, ee[0], ee[1], ee[2],
        s.intakePivotRadians(), 0, 0));
  }

  /**
   * Runs one scenario. Fills times (ns) and allocations (bytes) per step(), from index 0; returns [solves, overruns].
   *
   * @param record receives every cycle's outputs, or null
   */
  long[] run(Scenario sc, long[] times, long[] allocs, boolean paced, Consumer<Cycle> record) {
    var allocator = new SleipnirWrenchAllocator();
    var request = new StabilityAwareRequest(sc.pose() == Pose.LUMPED ? lumped : full.model(), Map::of,
        () -> Rotation3d.ZERO, () -> 0.0, wheels, allocator,
        new ThrottledVelocity(GodzillaStability.MAX_LINEAR_ACCEL, GodzillaStability.MAX_ANGULAR_ACCEL),
        new SkidDetector(POSITIONS), GodzillaStability.ZMP_MARGIN, 1.0 / DT);
    request.setAlignmentGate(GodzillaStability.ALIGNMENT_GATE);
    int n = sc.cycles();
    long periodNs = Math.round(DT * 1e9), overruns = 0;
    long next = System.nanoTime();
    double x = 0, y = 0, th = 0, vx = 0, vy = 0, w = 0; // true pose and field velocity
    double[] steer = new double[4]; // module angles, robot frame
    for (int i = 0; i < n; i++) {
      if (paced) {
        next += periodNs;
        long wait = next - System.nanoTime();
        if (wait > 0)
          LockSupport.parkNanos(wait);
        else
          next = System.nanoTime(); // behind: don't try to catch up
      }
      double t = i * DT;
      double c = Math.cos(th), s = Math.sin(th);
      double rvx = c * vx + s * vy, rvy = -s * vx + c * vy; // robot frame
      SwerveModuleVelocity[] measured = new SwerveModuleVelocity[4];
      for (int j = 0; j < 4; j++) {
        double wx = rvx - w * POSITIONS[j].getY(), wy = rvy + w * POSITIONS[j].getX();
        measured[j] = new SwerveModuleVelocity(wx * Math.cos(steer[j]) + wy * Math.sin(steer[j]),
            new Rotation2d(steer[j]));
      }
      var in = new StabilityAwareRequest.Inputs(Math.round(t * 1e9), new Pose2d(x, y, new Rotation2d(th)), t, DT,
          new ChassisVelocities(rvx, rvy, w), measured, sc.profile().target().apply(t), Rotation3d.ZERO, w,
          joints(sc.pose(), t));
      long a0 = alloc.bytes();
      long t0 = System.nanoTime();
      var out = request.step(in, kinematics);
      long t1 = System.nanoTime();
      long a1 = alloc.bytes();
      times[i] = t1 - t0;
      allocs[i] = a1 - a0;
      if (times[i] > periodNs)
        overruns++;
      var cmd = request.lastCommand();
      if (record != null)
        record.accept(new Cycle(sc.name(), i, request.lastScale(), request.lastTipScale(), cmd.vx, cmd.vy, cmd.omega,
            out.forcesNewtons()));

      // ---- plant: velocity follows the command (field frame), modules turn toward their commanded angles ----
      double cfx = c * cmd.vx - s * cmd.vy, cfy = s * cmd.vx + c * cmd.vy;
      double ax = (cfx - vx) / PLANT_LAG, ay = (cfy - vy) / PLANT_LAG, mag = Math.hypot(ax, ay);
      if (mag > MAX_ACCEL) {
        ax *= MAX_ACCEL / mag;
        ay *= MAX_ACCEL / mag;
      }
      vx += ax * DT;
      vy += ay * DT;
      w += Math.clamp((cmd.omega - w) / PLANT_LAG, -43, 43) * DT;
      x += vx * DT;
      y += vy * DT;
      th += w * DT;
      for (int j = 0; j < 4; j++) {
        double target = out.states()[j].angle.getRadians();
        double err = Math.IEEEremainder(target - steer[j], 2 * Math.PI);
        if (Math.abs(err) > Math.PI / 2)
          err = Math.IEEEremainder(err + Math.PI, 2 * Math.PI); // drive the other way instead
        steer[j] += Math.clamp(err, -STEER_RATE * DT, STEER_RATE * DT);
      }
    }
    return new long[] {allocator.solveCount(), overruns};
  }

  /**
   * Runs every scenario: one unpaced warm-up pass, then {@code reps} measured passes.
   *
   * @param record receives the first pass's cycle outputs (the warm-up; outputs are deterministic), or null
   * @param progress receives the pass number (0 = warm-up) as each pass starts, or null
   * @return per-scenario stats, then "ALL"
   */
  public List<Stats> runAll(Options opt, Consumer<Cycle> record, IntConsumer progress) {
    List<Scenario> list = scenarios();
    int k = list.size();
    long[][] times = new long[k][], allocs = new long[k][];
    long[] solves = new long[k], overruns = new long[k];
    for (int s = 0; s < k; s++) {
      times[s] = new long[list.get(s).cycles() * opt.reps()];
      allocs[s] = new long[times[s].length];
    }
    for (int rep = -1; rep < opt.reps(); rep++) {
      if (progress != null)
        progress.accept(rep + 1);
      for (int s = 0; s < k; s++) {
        int n = list.get(s).cycles();
        long[] tt = new long[n], aa = new long[n];
        long[] r = run(list.get(s), tt, aa, rep >= 0 && opt.paced(), rep < 0 ? record : null);
        if (rep >= 0) {
          System.arraycopy(tt, 0, times[s], rep * n, n);
          System.arraycopy(aa, 0, allocs[s], rep * n, n);
          solves[s] += r[0];
          overruns[s] += r[1];
        }
      }
    }
    List<Stats> out = new ArrayList<>(k + 1);
    for (int s = 0; s < k; s++)
      out.add(stats(list.get(s).name(), times[s], allocs[s], solves[s], (int) overruns[s]));
    out.add(stats("ALL", concat(times), concat(allocs), Arrays.stream(solves).sum(),
        (int) Arrays.stream(overruns).sum()));
    return out;
  }

  private static long[] concat(long[][] a) {
    return Arrays.stream(a).flatMapToLong(Arrays::stream).toArray();
  }

  private static double pct(long[] sorted, double p) {
    return sorted[Math.min(sorted.length - 1, (int) (sorted.length * p))] / 1e6;
  }

  Stats stats(String name, long[] times, long[] allocs, long solves, int overruns) {
    long[] t = times.clone();
    Arrays.sort(t);
    double meanAlloc = alloc.available() ? Arrays.stream(allocs).average().orElse(0) : Double.NaN;
    double mean = Arrays.stream(times).average().orElse(0) / 1e6;
    return new Stats(name, t.length, mean, pct(t, 0.5), pct(t, 0.9), pct(t, 0.99), t[t.length - 1] / 1e6, meanAlloc,
        (double) solves / times.length, overruns);
  }

  /** Bytes allocated by the current thread, where the JVM can tell (com.sun.management); 0 otherwise. */
  private interface AllocCounter {
    long bytes();

    boolean available();

    static AllocCounter create() {
      try {
        var threads = (com.sun.management.ThreadMXBean) java.lang.management.ManagementFactory.getThreadMXBean();
        threads.getCurrentThreadAllocatedBytes();
        return new AllocCounter() {
          public long bytes() {
            return threads.getCurrentThreadAllocatedBytes();
          }

          public boolean available() {
            return true;
          }
        };
      } catch (Throwable e) { // module absent on a trimmed JRE, or unsupported
        return new AllocCounter() {
          public long bytes() {
            return 0;
          }

          public boolean available() {
            return false;
          }
        };
      }
    }
  }
}
