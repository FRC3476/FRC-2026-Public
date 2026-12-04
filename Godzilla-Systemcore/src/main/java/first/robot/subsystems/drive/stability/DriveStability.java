package first.robot.subsystems.drive.stability;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import first.lib.orangeswerve.SkidDetector;
import first.lib.orangeswerve.SleipnirWrenchAllocator;
import first.lib.orangeswerve.StabilityAwareRequest;
import first.lib.orangeswerve.StabilityAwareRequest.WheelGeometry;
import first.lib.orangeswerve.ThrottledVelocity;
import first.lib.physics.RobotMassModel;
import first.lib.physics.RobotMassModel.Node;
import first.lib.physics.RigidBodyState;
import first.lib.physics.joints.JointState;
import first.lib.subsystems.VirtualSubsystem;
import first.lib.time.RobotTime;
import first.robot.generated.GodzillaMassModel;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.subsystems.drive.DriveConstants.DriveMode;
import first.robot.subsystems.drive.DriveSubsystem;
import first.robot.subsystems.drive.stability.GodzillaStability.MechanismStates;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.endeffector.EndEffector;
import first.robot.subsystems.intake.IntakePivot;
import java.util.Map;
import java.util.concurrent.atomic.AtomicLong;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * OrangeSwerve for Godzilla: owns the {@link StabilityAwareRequest}, feeds it the mechanism states and gyro, and logs
 * its telemetry under Drive/OrangeSwerve. The request runs on the drivetrain's odometry thread; this class publishes
 * immutable snapshots for it once per robot loop.
 */
public class DriveStability extends VirtualSubsystem {
  /** Which mass model the request plans with. */
  public enum ModelVariant {
    /** The CAD model with live mechanism states. */
    FULL,
    /** All mass in the chassis body at the chassis COM (see {@link GodzillaStability#lumpedChassisModel}). */
    LUMPED_CHASSIS
  }

  private static final String KEY = "Drive/OrangeSwerve/";
  private static final double ACCEL_FILTER_SECONDS = 0.04;

  private final DriveSubsystem drive;
  private final Elevator elevator;
  private final EndEffector endEffector;
  private final IntakePivot intakePivot;

  private final GodzillaMassModel.Model fullModel = GodzillaMassModel.build();
  private final RobotMassModel lumpedModel = GodzillaStability.lumpedChassisModel();
  private final WheelGeometry wheels;
  private final DoubleSupplier odometryThreadYawRate;
  private final LoggedNetworkChooser<DriveMode> modeChooser = new LoggedNetworkChooser<>("/SmartDashboard/Drive/Mode");
  private final LoggedNetworkBoolean alignmentGateToggle = new LoggedNetworkBoolean(
      "/SmartDashboard/Drive/OrangeSwerve/AlignmentGate", GodzillaStability.ALIGNMENT_GATE_DEFAULT);
  private volatile Boolean alignmentGateOverride = null;

  // Published once per robot loop, read on the odometry thread.
  private volatile MechanismStates mechanisms = MechanismStates.STOWED; // measured: q, qd, filtered derivative of qd
  private volatile MechanismStates requestMechanisms = MechanismStates.STOWED; // what the request sees
  private volatile Boolean plannedAccelOverride = null;
  private volatile Rotation3d imuRollPitch = Rotation3d.ZERO;
  private volatile ModelVariant variant = ModelVariant.FULL;
  private volatile Built built;

  private final LinearFilter elevatorAccel = LinearFilter.singlePoleIIR(ACCEL_FILTER_SECONDS, 0.02);
  private final LinearFilter endEffectorAccel = LinearFilter.singlePoleIIR(ACCEL_FILTER_SECONDS, 0.02);
  private final LinearFilter intakePivotAccel = LinearFilter.singlePoleIIR(ACCEL_FILTER_SECONDS, 0.02);
  private double lastTime = Double.NaN;
  private double lastElevatorVel, lastEndEffectorVel, lastIntakePivotVel;
  private double lastElevatorRef, lastEndEffectorRef, lastIntakePivotRef;
  private DriveMode lastMode = null;

  private final TipMonitor tipMonitor; // sim only (null otherwise)

  private final AtomicLong lastApplyNanos = new AtomicLong();
  private final AtomicLong maxApplyNanos = new AtomicLong(); // since the last periodic()
  private final AtomicLong applyErrors = new AtomicLong();
  private volatile String lastApplyError = "";

  /** The request, its skid detector and the model it was built with. */
  private record Built(StabilityAwareRequest request, SkidDetector skid, ModelVariant variant) {
  }

  public DriveStability(DriveSubsystem drive, Elevator elevator, EndEffector endEffector, IntakePivot intakePivot) {
    this.drive = drive;
    this.elevator = elevator;
    this.endEffector = endEffector;
    this.intakePivot = intakePivot;
    this.wheels = GodzillaStability.wheelGeometry(drive.getModuleLocations(),
        DriveConstants.kDrivetrain.getModuleConstants()[0]);
    this.odometryThreadYawRate = drive.createOdometryThreadYawRate();
    for (DriveMode m : DriveMode.values()) {
      if (m == DriveConstants.kDefaultDriveMode) {
        modeChooser.addDefault(m.name(), m);
      } else {
        modeChooser.add(m.name(), m);
      }
    }
    built = build(ModelVariant.FULL);
    logWheelPositionDifference();

    // Sim: judge tipping on the motion maple-sim actually produced, with the same model and joints the request uses.
    TipMonitor monitor = new TipMonitor(
        () -> built.variant() == ModelVariant.FULL ? fullModel.model() : lumpedModel,
        () -> built.variant() == ModelVariant.FULL ? GodzillaStability.jointStates(fullModel, mechanisms) : Map.of(),
        wheels.positions(), GodzillaStability.ZMP_MARGIN::meters, wheels.originHeightMeters(), 0.005);
    tipMonitor = drive.setSimPhysicsListener(monitor::update) ? monitor : null;
  }

  private volatile DriveMode modeOverride = null;

  /** The drive mode: the override if one is set, else the dashboard selection. */
  public DriveMode mode() {
    DriveMode o = modeOverride;
    if (o != null)
      return o;
    DriveMode m = modeChooser.get();
    return m == null ? DriveConstants.kDefaultDriveMode : m;
  }

  /**
   * Overrides the dashboard's Drive/Mode (null clears it). For sim tests: the chooser only sees selections from other
   * NetworkTables clients, not writes from inside the robot process.
   */
  public void setModeOverride(DriveMode mode) {
    modeOverride = mode;
  }

  /** Whether OrangeSwerve's alignment gate is on: the override if one is set, else the dashboard toggle. */
  public boolean alignmentGate() {
    Boolean o = alignmentGateOverride;
    return o != null ? o : alignmentGateToggle.get();
  }

  /**
   * Overrides the dashboard's Drive/OrangeSwerve/AlignmentGate (null clears it). For sim tests, like
   * {@link #setModeOverride}. Applies immediately.
   */
  public void setAlignmentGateOverride(Boolean on) {
    alignmentGateOverride = on;
    applyAlignmentGate(built.request());
  }

  private void applyAlignmentGate(StabilityAwareRequest r) {
    r.setAlignmentGate(alignmentGate() ? GodzillaStability.ALIGNMENT_GATE : null);
  }

  /** The current request; replaced when the model variant changes, so fetch it every cycle. */
  public StabilityAwareRequest request() {
    return built.request();
  }

  /** Sets the field-relative (blue-origin) velocity target and returns the request to apply. */
  public StabilityAwareRequest requestFor(ChassisVelocities fieldVelocity) {
    StabilityAwareRequest r = built.request();
    r.TargetFieldVelocity = fieldVelocity; // a fresh object every call (see TargetFieldVelocity)
    return r;
  }

  public ModelVariant modelVariant() {
    return variant;
  }

  /** Switches the mass model; rebuilds the request, which then re-syncs to the measured velocity. */
  public synchronized void setModelVariant(ModelVariant v) {
    if (v != built.variant()) {
      variant = v;
      built = build(v);
    }
  }

  /** Re-sync the request's velocity integrator and skid detector (enable, mode switch, pose reset). */
  public void reset() {
    Built b = built;
    b.request().reset();
    b.skid().reset();
  }

  /** The latest measured mechanism snapshot (accelerations from the filtered derivative of measured velocity). */
  public MechanismStates mechanismStates() {
    return mechanisms;
  }

  /** The latest mechanism snapshot the request sees: planned accelerations when that's on (see below). */
  public MechanismStates requestMechanismStates() {
    return requestMechanisms;
  }

  /**
   * Whether the request sees the mechanisms' planned accelerations (the change in each MotionMagic profile's planned
   * velocity, ClosedLoopReferenceSlope, between loops) instead of the filtered derivative of measured velocity, which
   * lags the arm's real acceleration. The tip monitor always uses the measured one. Default:
   * GodzillaStability.PLANNED_MECHANISM_ACCEL_DEFAULT.
   */
  public boolean plannedMechanismAccel() {
    Boolean o = plannedAccelOverride;
    return o != null ? o : GodzillaStability.PLANNED_MECHANISM_ACCEL_DEFAULT;
  }

  /** Overrides {@link #plannedMechanismAccel} (null clears it). For sim tests. */
  public void setPlannedMechanismAccelOverride(Boolean on) {
    plannedAccelOverride = on;
  }

  /** The sim-only tip monitor, or null off maple-sim. */
  public TipMonitor tipMonitor() {
    return tipMonitor;
  }

  /** apply() calls that threw and fell back to FieldCentric. */
  public long applyErrors() {
    return applyErrors.get();
  }

  /** Duration of the latest apply(), milliseconds. */
  public double lastApplyMillis() {
    return lastApplyNanos.get() / 1e6;
  }

  private Built build(ModelVariant v) {
    RobotMassModel model = v == ModelVariant.FULL ? fullModel.model() : lumpedModel;
    Supplier<Map<Node, JointState>> joints = v == ModelVariant.FULL
        ? () -> GodzillaStability.jointStates(fullModel, requestMechanisms)
        : Map::of;
    SkidDetector skid = new SkidDetector(wheels.positions());
    StabilityAwareRequest request = new TimedRequest(model, joints, () -> imuRollPitch, odometryThreadYawRate, wheels,
        new SleipnirWrenchAllocator(),
        new ThrottledVelocity(GodzillaStability.MAX_LINEAR_ACCEL, GodzillaStability.MAX_ANGULAR_ACCEL), skid,
        GodzillaStability.ZMP_MARGIN, drive.getOdometryFrequency());
    applyAlignmentGate(request);
    return new Built(request, skid, v);
  }

  /**
   * Times apply() and keeps an exception in the physics from escaping into the odometry thread: on failure it drives
   * the target with a plain FieldCentric request instead and counts the error.
   */
  private final class TimedRequest extends StabilityAwareRequest {
    private final SwerveRequest.FieldCentric fallback = new SwerveRequest.FieldCentric()
        .withForwardPerspective(SwerveRequest.ForwardPerspectiveValue.BlueAlliance)
        .withDriveRequestType(SwerveModule.DriveRequestType.Velocity);

    TimedRequest(RobotMassModel model, Supplier<Map<Node, JointState>> joints, Supplier<Rotation3d> imu,
        DoubleSupplier yawRate, WheelGeometry wheels, SleipnirWrenchAllocator allocator, ThrottledVelocity throttle,
        SkidDetector skid, StabilityAwareRequest.ZmpMargin margin, double hz) {
      super(model, joints, imu, yawRate, wheels, allocator, throttle, skid, margin, hz);
    }

    @Override
    public StatusCode apply(SwerveDrivetrain.SwerveControlParameters parameters,
        SwerveModule<?, ?, ?>... modulesToApply) {
      long t0 = System.nanoTime();
      try {
        return super.apply(parameters, modulesToApply);
      } catch (RuntimeException e) {
        applyErrors.incrementAndGet();
        lastApplyError = e.toString();
        reset(); // re-sync once the physics works again
        ChassisVelocities t = TargetFieldVelocity;
        return fallback.withVelocityX(t.vx).withVelocityY(t.vy).withRotationalRate(t.omega)
            .apply(parameters, modulesToApply);
      } finally {
        long dt = System.nanoTime() - t0;
        lastApplyNanos.set(dt);
        maxApplyNanos.accumulateAndGet(dt, Math::max);
      }
    }
  }

  @Override
  public void periodic() {
    updateMechanismStates();
    imuRollPitch = new Rotation3d(drive.getGyroRollRadians(), drive.getGyroPitchRadians(), 0.0);

    DriveMode mode = mode();
    if (mode != lastMode) {
      reset();
      lastMode = mode;
    }

    Built b = built;
    StabilityAwareRequest r = b.request();
    applyAlignmentGate(r);
    Logger.recordOutput(KEY + "Mode", mode.name());
    Logger.recordOutput(KEY + "AlignmentGate", r.alignmentGate() != null);
    Logger.recordOutput(KEY + "AlignScale", r.lastAlignScale());
    Logger.recordOutput(KEY + "ZmpMarginMeters", r.lastZmpMarginMeters());
    Logger.recordOutput(KEY + "PlannedMechanismAccel", plannedMechanismAccel());
    MechanismStates rq = requestMechanisms, ms = mechanisms;
    Logger.recordOutput(KEY + "EndEffectorAccelRequest", rq.endEffectorRadiansPerSecSq());
    Logger.recordOutput(KEY + "EndEffectorAccelMeasured", ms.endEffectorRadiansPerSecSq());
    Logger.recordOutput(KEY + "ElevatorAccelRequest", rq.elevatorMetersPerSecSq());
    Logger.recordOutput(KEY + "ElevatorAccelMeasured", ms.elevatorMetersPerSecSq());
    Logger.recordOutput(KEY + "ModelVariant", b.variant().name());
    Logger.recordOutput(KEY + "Scale", r.lastScale());
    Logger.recordOutput(KEY + "TipScale", r.lastTipScale());
    Logger.recordOutput(KEY + "ApplyMs", lastApplyNanos.get() / 1e6);
    Logger.recordOutput(KEY + "ApplyMaxMs", maxApplyNanos.getAndSet(0) / 1e6);
    Logger.recordOutput(KEY + "ApplyErrors", applyErrors.get());
    Logger.recordOutput(KEY + "LastApplyError", lastApplyError);
    Logger.recordOutput(KEY + "SkidResets", r.skidResets());
    var skid = r.lastSkidReport();
    Logger.recordOutput(KEY + "SkidWheelsFlagged", skid == null ? 0 : skid.numWheelsFlagged());
    var target = r.TargetFieldVelocity;
    Logger.recordOutput(KEY + "TargetFieldVelocity", new double[] {target.vx, target.vy, target.omega});

    if (tipMonitor != null) {
      var t = tipMonitor.drain();
      String tk = "Drive/TipMonitor/";
      Logger.recordOutput(tk + "ZmpMarginMeters", t.marginMeters());
      Logger.recordOutput(tk + "MinZmpMarginMeters", t.minMarginMeters()); // since the last loop (200 Hz samples)
      Logger.recordOutput(tk + "Zmp", t.zmp());
      Logger.recordOutput(tk + "NormalForcesNewtons", t.normalForces());
      Logger.recordOutput(tk + "Accel", new double[] {t.ax(), t.ay(), t.alpha()}); // field m/s^2, rad/s^2
      Logger.recordOutput(tk + "TipEvents", t.tipEvents());
      Logger.recordOutput(tk + "SecondsBelowZero", t.secondsBelowZero());
      Logger.recordOutput(tk + "SecondsBelowDesignMargin", t.secondsBelowDesignMargin());
      Logger.recordOutput(tk + "WheelLiftMeters", t.liftMeters()); // rigid-body rocking estimate (see TipMonitor)
    }

    // AdvantageScope 3D field: RobotPose3d is the robot (Robot_Godzilla), ComponentPoses its components (model_0..5,
    // relative to the robot). Both come from this same loop, so they stay in sync.
    var pose = drive.getPose();
    Logger.recordOutput(KEY + "RobotPose3d", new Pose3d(pose.getX(), pose.getY(), 0.0,
        new Rotation3d(drive.getGyroRollRadians(), drive.getGyroPitchRadians(), pose.getRotation().getRadians())));

    // Static model state at the current mechanism pose: COM and AdvantageScope component poses.
    MechanismStates s = mechanisms;
    if (b.variant() == ModelVariant.FULL) {
      var snap = evaluateStatic(fullModel.model(), GodzillaStability.jointStates(fullModel, s));
      Logger.recordOutput(KEY + "ModelCom", snap.comWorld());
      Logger.recordOutput(KEY + "ComponentPoses", GodzillaMassModel.componentPoses(fullModel, snap));
    } else {
      Logger.recordOutput(KEY + "ModelCom", evaluateStatic(lumpedModel, Map.of()).comWorld());
    }
    Logger.recordOutput(KEY + "MechanismStates", new double[] {
        s.elevatorMeters(), s.elevatorMetersPerSec(), s.elevatorMetersPerSecSq(),
        s.endEffectorRadians(), s.endEffectorRadiansPerSec(), s.endEffectorRadiansPerSecSq(),
        s.intakePivotRadians(), s.intakePivotRadiansPerSec(), s.intakePivotRadiansPerSecSq()});
  }

  private static RobotMassModel.Snapshot evaluateStatic(RobotMassModel model, Map<Node, JointState> joints) {
    var chassis = new RigidBodyState(model.root().body(), Pose3d.ZERO, Translation3d.ZERO, Translation3d.ZERO,
        Translation3d.ZERO, Translation3d.ZERO);
    return model.evaluate(chassis, joints);
  }

  private void updateMechanismStates() {
    double now = RobotTime.getTimestampSeconds();
    double ev = elevator.getVelocity();
    double pv = endEffector.getVelocity();
    double iv = intakePivot.getVelocity();
    double er = elevator.getReferenceVelocity();
    double pr = endEffector.getReferenceVelocity();
    double ir = intakePivot.getReferenceVelocity();
    double ea = 0, pa = 0, ia = 0; // measured: filtered derivative of the measured velocity
    double eaPlan = 0, paPlan = 0, iaPlan = 0; // planned: change in the profile's planned velocity
    if (!Double.isNaN(lastTime) && now - lastTime > 1e-4) {
      double dt = now - lastTime;
      ea = elevatorAccel.calculate((ev - lastElevatorVel) / dt);
      pa = endEffectorAccel.calculate((pv - lastEndEffectorVel) / dt);
      ia = intakePivotAccel.calculate((iv - lastIntakePivotVel) / dt);
      eaPlan = (er - lastElevatorRef) / dt;
      paPlan = (pr - lastEndEffectorRef) / dt;
      iaPlan = (ir - lastIntakePivotRef) / dt;
    }
    lastTime = now;
    lastElevatorVel = ev;
    lastEndEffectorVel = pv;
    lastIntakePivotVel = iv;
    lastElevatorRef = er;
    lastEndEffectorRef = pr;
    lastIntakePivotRef = ir;
    double eq = elevator.getCurrentPosition(), pq = endEffector.getCurrentPivotPosition(), iq = intakePivot
        .getPosition();
    MechanismStates measured = new MechanismStates(eq, ev, ea, pq, pv, pa, iq, iv, ia);
    mechanisms = measured;
    requestMechanisms = plannedMechanismAccel()
        ? new MechanismStates(eq, ev, eaPlan, pq, pv, paPlan, iq, iv, iaPlan)
        : measured;
  }

  private void logWheelPositionDifference() {
    Translation2d[] modules = wheels.positions();
    Translation2d[] cad = GodzillaMassModel.WHEEL_POSITIONS;
    double max = 0;
    for (int i = 0; i < Math.min(modules.length, cad.length); i++) {
      max = Math.max(max, modules[i].getDistance(cad[i]));
    }
    System.out.printf("[DriveStability] module locations vs CAD wheel positions: max difference %.4f m%n", max);
    Logger.recordMetadata("OrangeSwerveWheelPositionMaxDiffMeters", String.format("%.4f", max));
  }
}
