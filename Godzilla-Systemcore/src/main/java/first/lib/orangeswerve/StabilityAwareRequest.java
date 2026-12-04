package first.lib.orangeswerve;

import java.util.Map;
import java.util.function.Supplier;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;

import first.lib.physics.RigidBodyState;
import first.lib.physics.RobotMassModel;
import first.lib.physics.RobotMassModel.Node;
import first.lib.physics.RigidBody;
import first.lib.physics.joints.JointState;

import java.util.function.DoubleSupplier;

/**
 * Stability-aware swerve control request ("OrangeSwerve"). Each cycle it rate-limits the demanded acceleration, then
 * finds the largest scale {@code s} in [0, 1] on it that (1) keeps the zero-moment point inside the wheel polygon
 * (exact, closed form) and (2) keeps the required wrench within every wheel's friction and drive-motor limits
 * (bisection). The velocity command advances by {@code s * a * dt}, using the s computed this same cycle. Modules steer
 * to the kinematic wheel velocity, and the wrench is allocated across the wheels as a robot-centric wheel-force
 * feedforward.
 *
 * <p>
 * Assumptions: everything is evaluated on the contact plane, so a steady ramp is handled (roll and pitch come from the
 * IMU). Roll/pitch rates, bumps and non-planar floors are not modeled. The chassis body origin is
 * {@code originHeightMeters} above the contact plane. The velocity integration is done in a horizontal world frame, so
 * on a slope chassis-axis components are off by roughly cos(tilt). Braking is never fully blocked (see
 * {@link ThrottledVelocity}), so keep the ZMP margin {@code >= h_com * floorDecel / g} (see {@link ZmpMargin}).
 *
 * <p>
 * Example usage:
 *
 * <pre>{@code
 * // 1. Mass model: floating chassis as the root, mechanisms hung off it by joints.
 * RigidBody chassis = RigidBody.fromCad(chassisMass, chassisCom,
 *     chassisIxx, chassisIyy, chassisIzz, chassisIxy, chassisIxz, chassisIyz);
 * RobotMassModel model = new RobotMassModel(chassis);
 * Node elevator = model.add(model.root(), new PrismaticJoint(elevatorMountInChassisFrame,
 *     elevatorMountInElevatorFrame, elevatorBody, 0, 1.2));
 * Node arm = model.add(elevator, new RevoluteJoint(armMountInElevatorFrame, armMountInArmFrame, armBody));
 *
 * // 2. Wheel geometry, in the same order as the swerve modules.
 * var wheels = new StabilityAwareRequest.WheelGeometry(
 *     new Translation2d[] {frontLeft, frontRight, backLeft, backRight},
 *     new double[] {1.1, 1.1, 1.1, 1.1}, // friction coefficient per wheel
 *     new double[] {1.0, 1.0, 1.0, 1.0}, // stiffness; only ratios matter, equal is fine
 *     new DriveMotor(TalonFXMotorType.KRAKEN_X60_FOC, driveGearRatio, wheelRadiusMeters,
 *         driveStatorCurrentLimitAmps, 12.0),
 *     chassisOriginHeightMeters); // 0 if the chassis body origin is on the floor
 *
 * // 3. Build the request once. Suppliers are read every cycle.
 * var throttle = new ThrottledVelocity(8.0, 25.0); // driver-feel limits (m/s^2, rad/s^2); default brake floor
 * var skid = new SkidDetector(wheels.positions()); // same wheel order as the modules
 * var request = new StabilityAwareRequest(model,
 *     () -> Map.of(
 *         elevator, new JointState(elevatorHeight(), elevatorVel(), elevatorAccel()),
 *         arm, new JointState(armAngle(), armVel(), armAccel())),
 *     () -> imu.getRotation3d(), // roll/pitch used; yaw comes from the pose estimate
 *     () -> imu.getYawRateRadPerSec(), // rad/s, CCW positive
 *     wheels,
 *     new SleipnirWrenchAllocator(),
 *     throttle,
 *     skid,
 *     0.03, // ZMP margin inside the wheel polygon, meters
 *     drivetrain.getOdometryFrequency()); // Hz; the rate apply() runs at
 *
 * // After any hard pose reset (e.g. auto start): skid.reset();
 * // Telemetry: request.lastSkidReport(), request.skidResets()
 *
 * // 4. Drive with it. Only the field-relative target is supplied; limiting and throttling happen inside.
 * drivetrain.setDefaultCommand(drivetrain.applyRequest(() -> {
 *   request.TargetFieldVelocity = driverFieldRelativeTarget();
 *   return request;
 * }));
 * // Call request.reset() when re-enabling. It also re-syncs itself if apply() was idle for 250 ms.
 * // Telemetry: request.lastScale() (applied) and request.lastTipScale() (tip limit alone).
 * }</pre>
 */
public class StabilityAwareRequest implements SwerveRequest {
  /**
   * Field-relative velocity target (driver stick or trajectory), in the absolute (blue-origin) field frame.
   * Rate-limited and throttled internally. Written by the command thread and read by the odometry thread: assign a new
   * object, never mutate the current one.
   */
  public volatile ChassisVelocities TargetFieldVelocity = new ChassisVelocities();

  /**
   * The drivetrain's wheels, in module order. The arrays are copied on construction and by their accessors. The
   * constructor throws IllegalArgumentException if the per-wheel arrays differ in length or a stiffness isn't positive.
   *
   * @param positions wheel contact positions in the chassis frame, same order as modulesToApply
   * @param mu friction coefficient per wheel
   * @param stiffnessK vertical stiffness per wheel, for the normal-force split; only ratios matter (all equal is fine),
   *        all must be > 0
   * @param driveMotor the drive motor and gearing, the same on every module
   * @param originHeightMeters chassis body-frame origin height above the contact plane (0 = origin on the floor)
   */
  public record WheelGeometry(
      Translation2d[] positions,
      double[] mu,
      double[] stiffnessK,
      DriveMotor driveMotor,
      double originHeightMeters) {
    public WheelGeometry {
      int n = positions.length;
      if (mu.length != n || stiffnessK.length != n) {
        throw new IllegalArgumentException("per-wheel arrays must match positions length");
      }
      for (double k : stiffnessK) {
        if (!(k > 0))
          throw new IllegalArgumentException("stiffnessK must be > 0");
      }
      positions = positions.clone();
      mu = mu.clone();
      stiffnessK = stiffnessK.clone();
    }

    /** Number of wheels. */
    public int count() {
      return positions.length;
    }

    /** Wheel j's contact position in the chassis frame. */
    public Translation2d position(int j) {
      return positions[j];
    }

    /** Wheel j's friction coefficient. */
    public double mu(int j) {
      return mu[j];
    }

    /** The wheel contact positions (a copy). */
    @Override
    public Translation2d[] positions() {
      return positions.clone();
    }

    /** The friction coefficients (a copy). */
    @Override
    public double[] mu() {
      return mu.clone();
    }

    /** The wheel stiffnesses (a copy). */
    @Override
    public double[] stiffnessK() {
      return stiffnessK.clone();
    }
  }

  private static final long STALE_NANOS = 250_000_000L; // re-sync the integrator if apply() paused this long

  private final RobotMassModel model;
  private final Supplier<Map<Node, JointState>> mechanismStates; // this cycle's joint q, qd, qdd
  private final Supplier<Rotation3d> imuOrientation; // only roll/pitch are used; yaw comes from the pose estimate
  private final WheelGeometry wheels;
  private final WrenchAllocator allocator;
  private final ThrottledVelocity throttle;
  private final ZmpMargin zmpMargin;
  private volatile double lastZmpMargin = Double.NaN;
  private final StabilityCalculator stability;
  private final double nominalPeriod; // seconds; dt fallback when the drivetrain reports no update period

  private volatile boolean needsReset = true;
  private long lastApplyNanos = 0;
  private volatile double lastScale = 1.0;
  private volatile double lastTipScale = 1.0;
  private volatile ChassisVelocities lastCommand = new ChassisVelocities(); // chassis axes
  private volatile ChassisVelocities lastPlannedAccel = new ChassisVelocities(); // s * demand, chassis axes

  private final DoubleSupplier imuYawRate; // rad/s, CCW positive, same convention as ChassisVelocities.omega
  private final SkidDetector skid;

  private SwerveModuleVelocity[] moduleVel; // reused every cycle to avoid garbage
  private double[] driveMin, driveMax; // this cycle's drive-force limits along each wheel, from its measured speed
  private double[] wheelAccel0, wheelAccel1; // contact-point acceleration along each wheel at s = 0 and s = 1
  private volatile SkidDetector.SkidReport lastSkidReport;
  private volatile int skidResets;

  /**
   * Alignment gate: holds the acceleration while the modules are still turning toward where it would push, so the
   * command can't run ahead of the robot. Without it, a launch at 90 degrees to the wheels (or any big change of
   * direction near rest) ramps the command for the ~0.1 s the modules take to turn; CTRE cosine-scales the drive
   * meanwhile, the robot falls behind, and when the wheels line up the velocity loop recovers the gap at the traction
   * limit, past the tip limit (docs/orangeSwerveTesting.md, "Sideways lift").
   *
   * <p>
   * Each cycle, every wheel's target direction comes from the aim velocity: the command plus
   * {@code w * aimSeconds * demand}, where w fades from 1 at rest to 0 at {@code blendMetersPerSecond} (the command's
   * fastest wheel speed). So near rest the wheels point along the demanded acceleration, and at speed they follow the
   * kinematics as before. The acceleration scale s is multiplied by a ramp on the worst wheel's steering error (folded
   * into [0, 90 deg], since a wheel can drive either way): 1 up to {@code fullScaleErrorRadians}, 0 from
   * {@code zeroScaleErrorRadians}. Braking keeps its floor (see {@link ThrottledVelocity}).
   *
   * @param fullScaleErrorRadians steering error up to which s is not reduced
   * @param zeroScaleErrorRadians steering error from which s is 0; at most pi/2
   * @param aimSeconds how far ahead along the demand the wheels aim near rest
   * @param blendMetersPerSecond command wheel speed at which the aim has faded back to the kinematics
   */
  public record AlignmentGate(double fullScaleErrorRadians, double zeroScaleErrorRadians, double aimSeconds,
      double blendMetersPerSecond) {
    public AlignmentGate {
      if (!(fullScaleErrorRadians >= 0 && zeroScaleErrorRadians > fullScaleErrorRadians
          && zeroScaleErrorRadians <= Math.PI / 2))
        throw new IllegalArgumentException("need 0 <= fullScaleError < zeroScaleError <= pi/2");
      if (!(aimSeconds > 0) || !(blendMetersPerSecond > 0))
        throw new IllegalArgumentException("aimSeconds and blendMetersPerSecond must be > 0");
    }
  }

  // Traction search: the bracket it stops at, as a fraction of sTip. 0.005 of a 20 m/s^2 demand is 0.1 m/s^2; it was
  // 12 halvings (1/4096), which cost about a third more solves for no visible difference.
  private static final double SEARCH_TOLERANCE = 0.005;
  private double checkedS = Double.NaN; // s of the last feasible check this cycle, and its allocation (or null)
  private WrenchAllocator.Result checkedAllocation;

  private volatile AlignmentGate alignmentGate = null; // null = off
  private volatile double lastAlignScale = 1.0;
  private final Translation2d[] wheelPositions; // cached: WheelGeometry.positions() copies


  /**
   * With a fixed ZMP margin at any COM height.
   *
   * @param model the robot's mass model, chassis as the root
   * @param mechanismStates this cycle's joint states for every non-fixed joint in the model; read on the odometry
   *        thread
   * @param imuOrientation chassis orientation; only roll and pitch are used (yaw comes from the pose estimate)
   * @param imuYawRate gyro yaw rate, rad/s, CCW positive; read on the odometry thread every cycle, so it should be
   *        fresh
   * @param wheels wheel geometry, in module order
   * @param allocator how the required wrench is split over the wheels
   * @param throttle the velocity integrator and driver-feel limits; owned by this request from now on
   * @param skid the skid detector, same wheel order; owned by this request from now on
   * @param zmpMarginMeters distance the ZMP is kept inside the wheel polygon
   * @param odometryFrequencyHertz the rate apply() runs at, for the dt fallback
   * @throws IllegalArgumentException if the odometry frequency isn't positive
   */
  public StabilityAwareRequest(RobotMassModel model,
      Supplier<Map<Node, JointState>> mechanismStates, Supplier<Rotation3d> imuOrientation,
      DoubleSupplier imuYawRate, WheelGeometry wheels, WrenchAllocator allocator,
      ThrottledVelocity throttle, SkidDetector skid, double zmpMarginMeters, double odometryFrequencyHertz) {
    this(model, mechanismStates, imuOrientation, imuYawRate, wheels, allocator, throttle, skid,
        ZmpMargin.constant(zmpMarginMeters), odometryFrequencyHertz);
  }

  /**
   * With a ZMP margin that depends on the COM height (see {@link ZmpMargin}). The other parameters are as in the
   * fixed-margin constructor.
   */
  public StabilityAwareRequest(RobotMassModel model,
      Supplier<Map<Node, JointState>> mechanismStates, Supplier<Rotation3d> imuOrientation,
      DoubleSupplier imuYawRate, WheelGeometry wheels, WrenchAllocator allocator,
      ThrottledVelocity throttle, SkidDetector skid, ZmpMargin zmpMargin, double odometryFrequencyHertz) {
    this.model = model;
    this.mechanismStates = mechanismStates;
    this.imuOrientation = imuOrientation;
    this.imuYawRate = imuYawRate;
    this.wheels = wheels;
    this.allocator = allocator;
    this.throttle = throttle;
    this.skid = skid;
    this.zmpMargin = zmpMargin;
    this.stability = new StabilityCalculator(wheels.positions(), wheels.stiffnessK());
    this.wheelPositions = wheels.positions();
    if (!(odometryFrequencyHertz > 0)) {
      throw new IllegalArgumentException("odometry frequency must be > 0");
    }
    this.nominalPeriod = 1.0 / odometryFrequencyHertz;
  }

  /** Re-sync the velocity integrator to the measured robot on the next apply(). Call on enable. */
  public void reset() {
    needsReset = true;
  }

  /** The acceleration scale s applied on the most recent apply(). */
  public double lastScale() {
    return lastScale;
  }

  /** The tip limit alone on the most recent apply(), to tell which limit is binding. */
  public double lastTipScale() {
    return lastTipScale;
  }

  /** Turns the alignment gate on (with these settings) or off (null). Takes effect on the next apply(). */
  public void setAlignmentGate(AlignmentGate gate) {
    alignmentGate = gate;
  }

  /** The alignment gate's settings, or null when it's off. */
  public AlignmentGate alignmentGate() {
    return alignmentGate;
  }

  /** The alignment gate's factor on s on the most recent apply() (1 when it's off or the wheels are aligned). */
  public double lastAlignScale() {
    return lastAlignScale;
  }

  /** The ZMP margin the tip limit used on the most recent apply(), meters (it depends on the COM height). */
  public double lastZmpMarginMeters() {
    return lastZmpMargin;
  }

  /** The velocity command sent to the modules on the most recent apply(), chassis axes. */
  public ChassisVelocities lastCommand() {
    return lastCommand;
  }

  /** The scaled acceleration the most recent apply() planned for (s times the demand), chassis axes. */
  public ChassisVelocities lastPlannedAccel() {
    return lastPlannedAccel;
  }

  /**
   * The ZMP margin kept inside the wheel polygon, as a function of the COM height above the contact plane. A margin m
   * at height h reserves g m / h of acceleration before the ZMP reaches the edge, and covers a tilt of about m / h
   * radians (tilting by theta moves the COM toward the edge by about h theta). So a margin proportional to h keeps the
   * same reserve at every height, where a fixed margin is generous low and thin high. Either way keep it at least h *
   * floorDecel / g (see {@link ThrottledVelocity}).
   */
  @FunctionalInterface
  public interface ZmpMargin {
    /** The margin, meters, for a COM this high above the contact plane. */
    double meters(double comHeightMeters);

    /** The same margin at every height. */
    static ZmpMargin constant(double meters) {
      return h -> meters;
    }

    /** {@code max(minMeters, fraction * h)}: a fixed acceleration reserve of {@code fraction * g}. */
    static ZmpMargin proportional(double fraction, double minMeters) {
      return h -> Math.max(minMeters, fraction * h);
    }
  }

  /**
   * Everything one cycle reads from the drivetrain and the suppliers, so {@link #step} can run without hardware
   * (replays, benchmarks).
   *
   * @param nanoTime {@link System#nanoTime()} at the cycle, for the stale-integrator check
   * @param pose the drivetrain's fused pose estimate
   * @param timestamp drivetrain-timebase timestamp of this cycle, seconds
   * @param updatePeriod measured period since the last cycle, seconds; at or below 0.1 ms the nominal period is used
   * @param currentChassisVelocity the drivetrain's own chassis velocity estimate, chassis axes
   * @param measured each module's measured velocity, in module order
   * @param targetFieldVelocity the field-relative velocity target (see {@link #TargetFieldVelocity})
   * @param imuOrientation chassis orientation; only roll and pitch are used
   * @param imuYawRate gyro yaw rate, rad/s, CCW positive
   * @param joints joint states for every non-fixed joint in the model
   */
  public record Inputs(long nanoTime, Pose2d pose, double timestamp, double updatePeriod,
      ChassisVelocities currentChassisVelocity, SwerveModuleVelocity[] measured, ChassisVelocities targetFieldVelocity,
      Rotation3d imuOrientation, double imuYawRate, Map<Node, JointState> joints) {
  }

  /**
   * What one cycle commands.
   *
   * @param states each module's target velocity and angle, unoptimized, in module order
   * @param forcesNewtons each wheel's force feedforward [fx0, fy0, fx1, ...], chassis frame
   */
  public record Outputs(SwerveModuleVelocity[] states, double[] forcesNewtons) {
  }

  /**
   * Reads the drivetrain parameters and suppliers, runs {@link #step}, and sends each module a velocity request with
   * its wheel force feedforward. Called by CTRE on the odometry thread.
   */
  @Override
  public StatusCode apply(SwerveDrivetrain.SwerveControlParameters parameters,
      SwerveModule<?, ?, ?>... modulesToApply) {
    Inputs in = new Inputs(System.nanoTime(), parameters.currentPose, parameters.timestamp, parameters.updatePeriod,
        parameters.currentChassisVelocity, readModuleVelocities(modulesToApply), TargetFieldVelocity,
        imuOrientation.get(), imuYawRate.getAsDouble(), mechanismStates.get());
    Outputs out = step(in, parameters.kinematics);
    for (int j = 0; j < modulesToApply.length; j++) {
      // Steer follows the kinematics: a rolling wheel makes its sideways force through a small slip angle, so
      // pointing it along the allocated force would scrub it sideways. CTRE wants the unoptimized state (it flips and
      // cosine-scales internally) and a robot-centric force vector, of which only the part along the wheel can become
      // drive torque. The sideways part comes from the tire.
      var request = new SwerveModule.ModuleRequest()
          .withVelocity(out.states()[j])
          .withWheelForceFeedforwardX(out.forcesNewtons()[2 * j]) // chassis-frame newtons, tangent to the plane
          .withWheelForceFeedforwardY(out.forcesNewtons()[2 * j + 1])
          .withDriveRequest(SwerveModule.DriveRequestType.Velocity)
          .withSteerRequest(SwerveModule.SteerRequestType.MotionMagicExpo)
          .withUpdatePeriod(parameters.updatePeriod)
          .withEnableFOC(true);
      modulesToApply[j].apply(request);
    }
    return StatusCode.OK;
  }

  /**
   * One control cycle on already-read inputs: skid check, throttle, tip and traction limits, alignment gate, command,
   * allocation. Not thread-safe; apply() calls it on the odometry thread.
   *
   * @param kinematics the drivetrain's kinematics (module order as in {@code in.measured()})
   */
  public Outputs step(Inputs in, SwerveDriveKinematics kinematics) {
    Pose2d pose = in.pose();
    Rotation2d heading = pose.getRotation();
    double dt = in.updatePeriod() > 1e-4 ? in.updatePeriod() : nominalPeriod;
    double ts = in.timestamp(); // drivetrain timebase; vision timestamps must be converted to match

    long now = in.nanoTime();
    boolean resync = needsReset || now - lastApplyNanos > STALE_NANOS;
    lastApplyNanos = now;
    if (resync)
      skid.reset(); // restart the detector's own odometry and vision differencing from here

    // ---- skid detection on this cycle's module telemetry ----
    double gyro = in.imuYawRate();
    skid.updateImu(ts, gyro);
    SwerveModuleVelocity[] measured = in.measured();
    moduleVel = measured;
    SkidDetector.SkidReport report = skid.updateModules(ts, measured, pose);
    updateDriveLimits(measured);
    lastSkidReport = report;

    // Measured chassis velocity (chassis axes): the slip-robust wheel fit plus gyro yaw rate when the fit is
    // trustworthy, else the drivetrain's own estimate with the gyro's yaw rate.
    ChassisVelocities cur = in.currentChassisVelocity();
    boolean trust = !report.lowConfidence();
    ChassisVelocities meas = trust
        ? new ChassisVelocities(report.robustChassisVelocity().getX(), report.robustChassisVelocity().getY(), gyro)
        : new ChassisVelocities(cur.vx, cur.vy, gyro);

    boolean skidding = report.numWheelsFlagged() > 0 || report.gyroWheelMismatch() || report.globalSkid();
    if (resync) {
      throttle.reset(meas, heading);
      needsReset = false;
    } else if (skidding && trust) {
      throttle.reset(meas, heading); // command can't run ahead of the true velocity while slipping
      skidResets++;
    }

    // ---- this cycle's rate-limited, unscaled acceleration demand ----
    throttle.plan(in.targetFieldVelocity(), dt);
    ChassisVelocities demand = throttle.accel(heading); // chassis-axis components of world accel; omega = yaw accel

    // ---- full chassis orientation: roll/pitch from the IMU, yaw from the pose estimate ----
    Rotation3d imu = in.imuOrientation();
    Rotation3d rot = new Rotation3d(imu.getX(), imu.getY(), heading.getRadians());
    Translation3d originWorld = new Translation3d(pose.getX(), pose.getY(), 0);
    Pose3d pose3d = new Pose3d(originWorld, rot);
    FloorFrame floor = new FloorFrame(originWorld, rot, wheels.originHeightMeters());

    // Steady-tilt assumption: motion is in the chassis plane, rotation is about the plane normal only.
    Translation3d vel3 = new Translation3d(meas.vx, meas.vy, 0).rotateBy(rot);
    Translation3d omega = new Translation3d(0, 0, meas.omega).rotateBy(rot); // measured gyro
    Translation3d aCmd = new Translation3d(demand.vx, demand.vy, 0).rotateBy(rot);
    Translation3d alCmd = new Translation3d(0, 0, demand.omega).rotateBy(rot);
    Map<Node, JointState> joints = in.joints();

    // Support wrench at s = 0 and s = 1; exactly affine in s in between (see SupportWrench). Only the chassis
    // acceleration is scaled; joint accelerations are internal.
    RigidBody chassis = model.root().body();
    var c0 = new RigidBodyState(chassis, pose3d, vel3, Translation3d.ZERO, omega, Translation3d.ZERO);
    var c1 = new RigidBodyState(chassis, pose3d, vel3, aCmd, omega, alCmd);
    RobotMassModel.Snapshot s0 = model.evaluate(c0, joints);
    SupportWrench w0 = SupportWrench.of(s0, floor);
    SupportWrench w1 = SupportWrench.of(model.evaluate(c1, joints), floor);
    updateWheelAccelerations(c0, c1, floor);

    // ---- 1. tip limit (exact, closed form), with the margin for this COM height ----
    double comHeight = s0.comWorld().minus(originWorld).rotateBy(rot.inverse()).getZ() + wheels.originHeightMeters();
    double margin = zmpMargin.meters(comHeight);
    lastZmpMargin = margin;
    double sTip = stability.maxStableScale(w0, w1, margin);

    // ---- 2. traction/torque limit: bisection on s in [0, sTip] (yes/no only; no optimal solve) ----
    checkedS = Double.NaN;
    double s = 0.0;
    if (sTip > 0 && feasible(w0, w1, 0.0)) {
      if (feasible(w0, w1, sTip))
        s = sTip;
      else
        s = searchTraction(w0, w1, sTip);
    }
    // ---- 2b. alignment gate (optional): hold the acceleration while the modules turn to where it pushes ----
    AlignmentGate gate = alignmentGate;
    ChassisVelocities aim = null;
    double g = 1.0;
    if (gate != null) {
      double blend = aimBlend(throttle.speeds(heading), wheelPositions, gate);
      aim = aimVelocity(throttle.speeds(heading), demand, blend, gate);
      Rotation2d[] measuredAngles = new Rotation2d[moduleVel.length];
      for (int j = 0; j < measuredAngles.length; j++)
        measuredAngles[j] = moduleVel[j].angle;
      g = alignmentScale(aim, wheelPositions, measuredAngles, gate);
      s *= g;
      if (blend <= 0)
        aim = null; // at speed the wheels follow the kinematics as before
    }
    lastAlignScale = g;
    lastScale = s;
    lastTipScale = sTip;

    // ---- 3. advance the velocity command with the s just computed (brake floor applied inside) ----
    throttle.commit(s, dt);
    ChassisVelocities speeds = throttle.speeds(heading);
    lastCommand = speeds;
    lastPlannedAccel = new ChassisVelocities(s * demand.vx, s * demand.vy, s * demand.omega);

    // ---- 4. final allocation (the only full minimax solve per cycle) + module commands ----
    // The search may already have solved the allocation at exactly this s (a feasible check that reached the solver).
    double[] f = (s == checkedS && checkedAllocation != null ? checkedAllocation : allocate(w0, w1, s))
        .forcesNewtons();
    SwerveModuleVelocity[] kin = kinematics.toSwerveModuleVelocities(speeds);
    if (aim != null)
      steerToAim(kin, aim, wheelPositions);
    return new Outputs(kin, f);
  }

  /**
   * The alignment gate's blend weight w: 1 at rest, falling linearly to 0 when the command's fastest wheel speed
   * reaches blendMetersPerSecond.
   */
  static double aimBlend(ChassisVelocities command, Translation2d[] positions, AlignmentGate gate) {
    double maxWheel = 0;
    for (Translation2d p : positions)
      maxWheel = Math.max(maxWheel, Math.hypot(command.vx - command.omega * p.getY(),
          command.vy + command.omega * p.getX()));
    return Math.max(0.0, 1.0 - maxWheel / gate.blendMetersPerSecond());
  }

  /** The aim velocity, chassis axes: the command plus blend * aimSeconds * demand. */
  static ChassisVelocities aimVelocity(ChassisVelocities command, ChassisVelocities demand, double blend,
      AlignmentGate gate) {
    double k = blend * gate.aimSeconds();
    return new ChassisVelocities(command.vx + k * demand.vx, command.vy + k * demand.vy,
        command.omega + k * demand.omega);
  }

  /** Wheel direction for a chassis velocity (chassis axes) at a wheel position, or null when that wheel is still. */
  static Rotation2d wheelDirection(ChassisVelocities v, Translation2d p) {
    double x = v.vx - v.omega * p.getY(), y = v.vy + v.omega * p.getX();
    return Math.hypot(x, y) < 1e-6 ? null : new Rotation2d(x, y);
  }

  /** Steering error between two wheel directions, folded into [0, pi/2] since a wheel can drive either way. */
  static double foldedError(Rotation2d target, Rotation2d measured) {
    double e = Math.abs(target.minus(measured).getRadians());
    return Math.min(e, Math.PI - e);
  }

  /**
   * The gate's factor on s: a ramp on the worst wheel's folded error between its aim direction and its measured one.
   */
  static double alignmentScale(ChassisVelocities aim, Translation2d[] positions, Rotation2d[] measured,
      AlignmentGate gate) {
    double worst = 0;
    for (int j = 0; j < positions.length; j++) {
      Rotation2d dir = wheelDirection(aim, positions[j]);
      if (dir != null)
        worst = Math.max(worst, foldedError(dir, measured[j]));
    }
    double full = gate.fullScaleErrorRadians(), zero = gate.zeroScaleErrorRadians();
    return Math.clamp((zero - worst) / (zero - full), 0.0, 1.0);
  }

  /**
   * Points each wheel along its aim direction (near rest, where the kinematic direction of a tiny command means
   * nothing), driving at the kinematic speed's component along it.
   */
  static void steerToAim(SwerveModuleVelocity[] kin, ChassisVelocities aim, Translation2d[] positions) {
    for (int j = 0; j < kin.length; j++) {
      Rotation2d dir = wheelDirection(aim, positions[j]);
      if (dir != null)
        kin[j] = new SwerveModuleVelocity(kin[j].velocity * kin[j].angle.minus(dir).getCos(), dir);
    }
  }

  private record Demand(WrenchAllocator.WheelLimits[] limits, double fx, double fy, double mz) {
  }

  /**
   * Per-wheel limits and the required in-plane wrench at acceleration scale s. The drive limits act along each wheel's
   * measured direction, which is what the module projects the force feedforward onto, less the force the motor spends
   * accelerating its own rotor.
   */
  private Demand demandAt(SupportWrench w0, SupportWrench w1, double s) {
    SupportWrench w = w0.interpolate(w1, s);
    double[] n = stability.normalForces(w);
    double rotorMass = wheels.driveMotor().reflectedMassKg();
    var limits = new WrenchAllocator.WheelLimits[n.length];
    for (int j = 0; j < n.length; j++) {
      double rotorForce = rotorMass * (wheelAccel0[j] + s * (wheelAccel1[j] - wheelAccel0[j]));
      // Clamped so the range keeps 0: past these the motor can't even keep its rotor up and the command is infeasible
      // through the other limits anyway.
      limits[j] = new WrenchAllocator.WheelLimits(wheels.position(j), moduleVel[j].angle,
          wheels.mu(j) * n[j], Math.min(0.0, driveMin[j] - rotorForce), Math.max(0.0, driveMax[j] - rotorForce));
    }
    // includes internal-motion reactions and slope gravity
    return new Demand(limits, w.force().getX(), w.force().getY(), w.moment().getZ());
  }

  /** Acceleration of each wheel's contact point along its rolling direction, at s = 0 and s = 1. */
  private void updateWheelAccelerations(RigidBodyState c0, RigidBodyState c1, FloorFrame floor) {
    int n = wheels.count();
    if (wheelAccel0 == null || wheelAccel0.length != n) {
      wheelAccel0 = new double[n];
      wheelAccel1 = new double[n];
    }
    for (int j = 0; j < n; j++) {
      Translation2d p = wheels.position(j);
      Translation3d contact = floor.planePoint(p.getX(), p.getY());
      Rotation2d dir = moduleVel[j].angle;
      Translation3d a0 = floor.toChassis(c0.accelerationAt(contact));
      Translation3d a1 = floor.toChassis(c1.accelerationAt(contact));
      wheelAccel0[j] = a0.getX() * dir.getCos() + a0.getY() * dir.getSin();
      wheelAccel1[j] = a1.getX() * dir.getCos() + a1.getY() * dir.getSin();
    }
  }

  /** This cycle's drive-force limits along each wheel, from its measured speed (before the rotor's share). */
  private void updateDriveLimits(SwerveModuleVelocity[] measured) {
    if (driveMin == null || driveMin.length != measured.length) {
      driveMin = new double[measured.length];
      driveMax = new double[measured.length];
    }
    for (int j = 0; j < measured.length; j++) {
      driveMin[j] = wheels.driveMotor().minForceNewtons(measured[j].velocity);
      driveMax[j] = wheels.driveMotor().maxForceNewtons(measured[j].velocity);
    }
  }

  private SwerveModuleVelocity[] readModuleVelocities(SwerveModule<?, ?, ?>[] modules) {
    if (moduleVel == null || moduleVel.length != modules.length)
      moduleVel = new SwerveModuleVelocity[modules.length];
    for (int j = 0; j < modules.length; j++)
      moduleVel[j] = modules[j].getCurrentVelocity();
    return moduleVel;
  }

  /** The full allocation at acceleration scale s. */
  private WrenchAllocator.Result allocate(SupportWrench w0, SupportWrench w1, double s) {
    Demand d = demandAt(w0, w1, s);
    return allocator.allocate(d.limits(), d.fx(), d.fy(), d.mz());
  }

  /** Feasibility at s; remembers the allocation when the check computed it and it was feasible. */
  private boolean feasible(SupportWrench w0, SupportWrench w1, double s) {
    Demand d = demandAt(w0, w1, s);
    WrenchAllocator.Check c = allocator.check(d.limits(), d.fx(), d.fy(), d.mz());
    if (c.feasible()) {
      checkedS = s;
      checkedAllocation = c.allocation();
    }
    return c.feasible();
  }

  /**
   * Bisection for the largest feasible s in (0, sTip), given s = 0 feasible and s = sTip not; stops once the bracket is
   * narrower than SEARCH_TOLERANCE * sTip. (Starting from a window around last cycle's answer was tried: no gain.)
   */
  private double searchTraction(SupportWrench w0, SupportWrench w1, double sTip) {
    double lo = 0.0, hi = sTip; // lo feasible, hi infeasible
    while (hi - lo > SEARCH_TOLERANCE * sTip) {
      double mid = 0.5 * (lo + hi);
      if (feasible(w0, w1, mid))
        lo = mid;
      else
        hi = mid;
    }
    return lo;
  }

  /** Most recent skid report, for telemetry. */
  public SkidDetector.SkidReport lastSkidReport() {
    return lastSkidReport;
  }

  /** Number of skid-triggered integrator resets since construction. */
  public int skidResets() {
    return skidResets;
  }
}
