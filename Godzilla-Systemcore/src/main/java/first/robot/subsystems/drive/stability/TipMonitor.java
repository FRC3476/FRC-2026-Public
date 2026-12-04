package first.robot.subsystems.drive.stability;

import first.lib.orangeswerve.FloorFrame;
import first.lib.orangeswerve.StabilityCalculator;
import first.lib.orangeswerve.SupportWrench;
import first.lib.physics.RigidBodyState;
import first.lib.physics.RobotMassModel;
import first.lib.physics.RobotMassModel.Node;
import first.lib.physics.joints.JointState;
import java.util.Map;
import java.util.function.Supplier;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Sim-only ground truth for tipping. The sims can't tip, so this evaluates the mass model on the motion that actually
 * happened (maple-sim's chassis velocity, differentiated) and reports where the zero-moment point sits relative to the
 * wheel polygon. It sees the same mass model and joint states as OrangeSwerve, whichever drive mode is running, so the
 * two modes are judged alike.
 *
 * <p>
 * {@link #update} runs on the sim thread after each physics step; {@link #drain} hands the results to the robot loop
 * for logging. A tip event is the ZMP outside the polygon (a wheel would lift) for at least two consecutive samples.
 *
 * <p>
 * A ZMP outside the polygon only says the support can't supply the moment. How far a wheel actually lifts depends on
 * how long that lasts, so the monitor also integrates the robot as a rigid body rocking about its tipping edge:
 * {@code I_edge θ'' = -Fz · margin}, with θ clamped at 0 (wheels down) and {@code I_edge = m (h² + d²)}, where h is the
 * COM height and d the COM's distance in from the nearest edge. The COM's own inertia is left out, so this
 * overestimates the lift. The far wheels rise by about {@code θ · 2d}. This is an estimate: the edge can change while a
 * wheel is up, and the ZMP's edge is taken as the pivot. Once θ reaches atan(d / h) the COM is over the edge and the
 * robot falls over: the run is flagged as tipped over and the rocking restarts from flat, since the small-angle model
 * means nothing past that point (about 31° and 320 mm of lift at L4).
 */
public final class TipMonitor {
  /** Low-pass time constant on the differentiated velocity, seconds. */
  public static final double ACCEL_FILTER_SECONDS = 0.02;
  private static final int EVENT_SAMPLES = 2;

  /** The latest sample and the counters since the last {@link #reset}; minMargin is since the last drain. */
  public record Snapshot(
      double marginMeters, double minMarginMeters, Translation2d zmp, double[] normalForces,
      double ax, double ay, double alpha, int tipEvents, double secondsBelowZero, double secondsBelowDesignMargin,
      double timestampSeconds, Pose2d pose, double vx, double vy, double omega, double maxAccelSinceReset,
      double liftMeters, double maxLiftMetersSinceReset, double maxTiltRadiansSinceReset, boolean tippedOver) {
  }

  private final Supplier<RobotMassModel> model;
  private final Supplier<Map<Node, JointState>> joints;
  private final StabilityCalculator stability;
  private final java.util.function.DoubleUnaryOperator designMargin; // COM height -> meters
  private final double originHeightMeters;
  private final double samplePeriod;

  private final LinearFilter axFilter;
  private final LinearFilter ayFilter;
  private final LinearFilter alphaFilter;
  private double lastT = Double.NaN;
  private double lastVx, lastVy, lastOmega;

  // Guarded by this.
  private double margin = Double.NaN;
  private double minMargin = Double.POSITIVE_INFINITY;
  private double minMarginSinceReset = Double.POSITIVE_INFINITY;
  private Translation2d zmp = Translation2d.ZERO;
  private double[] normalForces = new double[0];
  private double ax, ay, alpha;
  private double lastTimestamp = Double.NaN;
  private Pose2d lastPose = Pose2d.ZERO;
  private double pubVx, pubVy, pubOmega; // velocity published with the sample (lastVx etc. belong to the sim thread)
  private double maxAccel;
  private int belowCount;
  private int tipEvents;
  private double secondsBelowZero;
  private double secondsBelowDesign;
  private double liftMeters;
  private double maxLift;
  private double maxTilt;
  private boolean tippedOver; // since reset

  // Rigid-body rocking about the tipping edge (sim thread only).
  private double tilt; // radians, >= 0
  private double tiltRate; // rad/s

  public TipMonitor(Supplier<RobotMassModel> model, Supplier<Map<Node, JointState>> joints,
      Translation2d[] wheelPositions, java.util.function.DoubleUnaryOperator designMargin, double originHeightMeters,
      double samplePeriodSeconds) {
    this.model = model;
    this.joints = joints;
    double[] stiffness = new double[wheelPositions.length];
    java.util.Arrays.fill(stiffness, 1.0);
    this.stability = new StabilityCalculator(wheelPositions, stiffness);
    this.designMargin = designMargin;
    this.originHeightMeters = originHeightMeters;
    this.samplePeriod = samplePeriodSeconds;
    axFilter = LinearFilter.singlePoleIIR(ACCEL_FILTER_SECONDS, samplePeriodSeconds);
    ayFilter = LinearFilter.singlePoleIIR(ACCEL_FILTER_SECONDS, samplePeriodSeconds);
    alphaFilter = LinearFilter.singlePoleIIR(ACCEL_FILTER_SECONDS, samplePeriodSeconds);
  }

  /**
   * One physics step: the chassis pose and field-relative velocity at time t (seconds). Every step advances the physics
   * by exactly the sample period, so that is the dt used, not the difference of the timestamps: the notifier's
   * wall-clock jitter (steps 4 and 6 ms apart) would otherwise scale the differentiated acceleration by the same ratio.
   */
  public void update(double t, Pose2d pose, ChassisVelocities fieldVelocity) {
    double dt = Double.isNaN(lastT) ? 0 : samplePeriod;
    double vx = fieldVelocity.vx, vy = fieldVelocity.vy, w = fieldVelocity.omega;
    double fax = 0, fay = 0, falpha = 0;
    if (dt > 1e-6) {
      fax = axFilter.calculate((vx - lastVx) / dt);
      fay = ayFilter.calculate((vy - lastVy) / dt);
      falpha = alphaFilter.calculate((w - lastOmega) / dt);
    }
    lastT = t;
    lastVx = vx;
    lastVy = vy;
    lastOmega = w;
    if (dt <= 1e-6)
      return;

    Rotation3d rot = new Rotation3d(0, 0, pose.getRotation().getRadians());
    Translation3d originWorld = new Translation3d(pose.getX(), pose.getY(), 0);
    RobotMassModel m = model.get();
    var chassis = new RigidBodyState(m.root().body(), new Pose3d(originWorld, rot), new Translation3d(vx, vy, 0),
        new Translation3d(fax, fay, 0), new Translation3d(0, 0, w), new Translation3d(0, 0, falpha));
    var snap = m.evaluate(chassis, joints.get());
    SupportWrench wrench = SupportWrench.of(snap, new FloorFrame(originWorld, rot, originHeightMeters));
    double mg = stability.zmpMargin(wrench);
    Translation2d z = stability.zmp(wrench);
    double[] forces = stability.normalForces(wrench);

    // Rocking about the tipping edge: COM height h and its distance d in from the nearest edge, chassis frame.
    Translation3d com = snap.comWorld().minus(originWorld).rotateBy(rot.inverse());
    double h = com.getZ() + originHeightMeters;
    double d = Math.max(0.05, stability.zmpMargin(new SupportWrench(new Translation3d(0, 0, 1),
        new Translation3d(com.getY(), -com.getX(), 0))));
    double fz = wrench.force().getZ();
    if (Double.isFinite(mg) && (tilt > 0 || mg < 0)) {
      double iEdge = snap.totalMassKg() * (h * h + d * d);
      tiltRate += -fz * mg / iEdge * dt;
      tilt += tiltRate * dt;
      if (tilt <= 0) {
        tilt = 0;
        tiltRate = 0;
      }
    }
    double critical = Math.atan2(d, h);
    boolean over = tilt >= critical;
    double lift = Math.min(tilt, critical) * 2 * d;
    if (over) {
      tilt = 0;
      tiltRate = 0;
    }

    synchronized (this) {
      margin = mg;
      minMargin = Math.min(minMargin, mg);
      minMarginSinceReset = Math.min(minMarginSinceReset, mg);
      zmp = z == null ? Translation2d.ZERO : z;
      normalForces = forces;
      ax = fax;
      ay = fay;
      alpha = falpha;
      lastTimestamp = t;
      lastPose = pose;
      pubVx = vx;
      pubVy = vy;
      pubOmega = w;
      maxAccel = Math.max(maxAccel, Math.hypot(fax, fay));
      if (mg < 0) {
        belowCount++;
        secondsBelowZero += dt;
        if (belowCount == EVENT_SAMPLES)
          tipEvents++;
      } else {
        belowCount = 0;
      }
      if (mg < designMargin.applyAsDouble(h))
        secondsBelowDesign += dt;
      liftMeters = lift;
      maxLift = Math.max(maxLift, lift);
      maxTilt = Math.max(maxTilt, tilt);
      tippedOver |= over;
    }
  }

  /** The latest results; resets the since-last-drain minimum margin. */
  public synchronized Snapshot drain() {
    Snapshot s = snapshot(minMargin);
    minMargin = Double.POSITIVE_INFINITY;
    return s;
  }

  /** Counters since the last {@link #reset}, without disturbing the robot loop's drain; minMargin is since reset. */
  public synchronized Snapshot peek() {
    return snapshot(minMarginSinceReset);
  }

  private Snapshot snapshot(double min) {
    return new Snapshot(margin, min, zmp, normalForces.clone(), ax, ay, alpha, tipEvents, secondsBelowZero,
        secondsBelowDesign, lastTimestamp, lastPose, pubVx, pubVy, pubOmega, maxAccel, liftMeters, maxLift, maxTilt,
        tippedOver);
  }

  /** Clears the event counter and timers (between experiment runs). */
  public synchronized void reset() {
    minMarginSinceReset = Double.POSITIVE_INFINITY;
    maxAccel = 0;
    belowCount = 0;
    tipEvents = 0;
    secondsBelowZero = 0;
    secondsBelowDesign = 0;
    maxLift = 0;
    maxTilt = 0;
    tippedOver = false;
    minMargin = Double.POSITIVE_INFINITY;
  }

  /** Sample period the monitor was built for, seconds. */
  public double samplePeriod() {
    return samplePeriod;
  }
}
