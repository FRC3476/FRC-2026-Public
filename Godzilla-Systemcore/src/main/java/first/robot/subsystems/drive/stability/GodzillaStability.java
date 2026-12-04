package first.robot.subsystems.drive.stability;

import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import first.lib.orangeswerve.DriveMotor;
import first.lib.orangeswerve.StabilityAwareRequest;
import first.lib.orangeswerve.StabilityAwareRequest.WheelGeometry;
import first.lib.physics.RigidBody;
import first.lib.physics.RobotMassModel;
import first.lib.physics.RobotMassModel.Node;
import first.lib.physics.joints.JointState;
import first.lib.subsystems.util.TalonFXMotorType;
import first.robot.generated.GodzillaMassModel;
import java.util.HashMap;
import java.util.Map;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Maps Godzilla's mechanism positions onto the generated CAD mass model ({@link GodzillaMassModel}) and builds the
 * OrangeSwerve wheel geometry. Pure functions; {@link DriveStability} owns the live state.
 *
 * <p>
 * Model joint coordinates are zero at the CAD pose (elevator at the bottom). The pivots' code angles are 0 where the
 * pivot's center of mass is level with its axis, so their offsets come from the CAD COM direction.
 */
public final class GodzillaStability {
  private GodzillaStability() {}

  /**
   * Continuous rigging: the carriage (elevatorStage3, relative to stage 2) rises this far before it picks up the middle
   * stage (elevatorStage2, relative to the chassis); then they rise together. The CAD's roller-on-rail upper bound, not
   * a measured hard stop.
   */
  public static final double CARRIAGE_TRAVEL_METERS = GodzillaMassModel.ELEVATOR_STAGE_3_MAX_TRAVEL_METERS;

  /**
   * Sign from code angle to model angle. Both pivots' model axes point along robot -Y, so a positive model angle raises
   * a forward-pointing arm. The end effector's COM is behind its axis at code angle 0 (the elevator sits 0.24 m behind
   * center, and only a rearward arm reaches past the bumper at L4), so raising it is a negative model angle: -1.
   */
  public static final double END_EFFECTOR_CODE_TO_MODEL_SIGN = -1.0;

  /** End effector code angle at the CAD pose, from its CAD COM direction (about -93.05 deg: hanging down). */
  public static final double END_EFFECTOR_CODE_ANGLE_AT_CAD_RADIANS = comAngleAtCad(GodzillaMassModel.END_EFFECTOR,
      GodzillaMassModel.END_EFFECTOR_PARENT_MOUNT.getRotation(), END_EFFECTOR_CODE_TO_MODEL_SIGN);

  /** The intake deploys forward and down: its COM is ahead of its axis at code angle 0, sign +1. */
  public static final double INTAKE_PIVOT_CODE_TO_MODEL_SIGN = 1.0;

  /**
   * Intake code angle at the CAD pose, from its CAD COM direction (about 85.9 deg, nearly straight up). The intake's
   * hard-stop positions in IntakeConstants come from the same CAD in the same frame: the down stop, 25C-INT-P023
   * against 25C-INT-P016#3, is -114.118 deg from the CAD pose, the up stop (against P016#2) +17.972 deg.
   */
  public static final double INTAKE_PIVOT_CODE_ANGLE_AT_CAD_RADIANS = comAngleAtCad(GodzillaMassModel.INTAKE_PIVOT,
      GodzillaMassModel.INTAKE_PIVOT_PARENT_MOUNT.getRotation(), INTAKE_PIVOT_CODE_TO_MODEL_SIGN);

  /**
   * Code angle of a pivot at the CAD pose: the angle of its COM above level, measured toward the side its COM is on at
   * code angle 0 (forward for sign +1, backward for -1). The mount rotation turns the body-frame COM into the parent
   * frame, whose x is forward and z up (the elevator stages add no rotation).
   */
  static double comAngleAtCad(RigidBody body, Rotation3d parentMountRotation, double sign) {
    Translation3d com = body.comBody.rotateBy(parentMountRotation);
    return Math.atan2(com.getZ(), sign * com.getX());
  }

  /** Friction coefficient per wheel; matches the maple-sim wheel COF. */
  public static final double WHEEL_MU = 1.2;

  /**
   * ZMP margin inside the wheel polygon: max(0.02 m, 0.12 h) for COM height h. 0.12 h keeps 0.12 g (1.2 m/s^2) of
   * acceleration in reserve at any height and covers a tilt of about 0.12 rad; it's above the brake floor's h * 0.5 / g
   * = 0.051 h. That's 0.030 m elevator down (h = 0.25 m, the old fixed margin), about 0.056 m at L4 (h = 0.47 m; it was
   * 0.03, a 0.6 m/s^2 reserve) and the 0.02 m floor on the lumped model (h = 0.15 m).
   */
  public static final StabilityAwareRequest.ZmpMargin ZMP_MARGIN = StabilityAwareRequest.ZmpMargin.proportional(0.12,
      0.02);

  /**
   * OrangeSwerve's cap on the linear acceleration demand, m/s^2. 20 is above the friction limit (mu g = 11.8) and every
   * tip limit, so it never binds: the traction and tip limits set the acceleration. It was 8 (a driver-feel cap), which
   * bound in the lumped and elevator-down cases and cost stopping distance.
   */
  public static final double MAX_LINEAR_ACCEL = 20.0;

  /**
   * OrangeSwerve's cap on the yaw acceleration demand, rad/s^2. Friction alone allows about mu m g r / Izz = 1.2 * 66.8
   * * 9.81 * 0.434 / 7.85 = 43 rad/s^2, so 80 never binds on its own. It was 25 (a driver-feel cap). It still bounds
   * the demand: ThrottledVelocity scales translation and yaw by one s, so an unbounded yaw demand (a step in the
   * yaw-rate target over one 4 ms cycle) would shrink s, and with it the translation, to almost nothing.
   */
  public static final double MAX_ANGULAR_ACCEL = 80.0;

  /**
   * Whether OrangeSwerve's alignment gate starts on (StabilityAwareRequest.AlignmentGate). Toggle at runtime with the
   * dashboard's Drive/OrangeSwerve/AlignmentGate, or in agent sim tests with -PalignGate=true|false.
   */
  public static final boolean ALIGNMENT_GATE_DEFAULT = true;

  /**
   * Whether OrangeSwerve sees the mechanisms' planned accelerations (from their MotionMagic profiles) instead of the
   * filtered derivative of measured velocity (DriveStability.plannedMechanismAccel). In agent sim tests:
   * -PplannedAccel=true|false.
   */
  public static final boolean PLANNED_MECHANISM_ACCEL_DEFAULT = true;

  /**
   * Alignment gate settings: full acceleration with every wheel within 15 deg of where it should point, none past 45
   * deg; near rest the wheels aim 0.1 s along the demand, fading out by 0.3 m/s of wheel speed.
   */
  public static final StabilityAwareRequest.AlignmentGate ALIGNMENT_GATE = new StabilityAwareRequest.AlignmentGate(
      Math.toRadians(15), Math.toRadians(45), 0.1, 0.3);

  /** Measured mechanism state in code units (elevator meters, pivots radians), with filtered accelerations. */
  public record MechanismStates(
      double elevatorMeters, double elevatorMetersPerSec, double elevatorMetersPerSecSq,
      double endEffectorRadians, double endEffectorRadiansPerSec, double endEffectorRadiansPerSecSq,
      double intakePivotRadians, double intakePivotRadiansPerSec, double intakePivotRadiansPerSecSq) {
    /** Every joint at the CAD pose, still. */
    public static final MechanismStates STOWED = new MechanismStates(0, 0, 0,
        END_EFFECTOR_CODE_ANGLE_AT_CAD_RADIANS, 0, 0, INTAKE_PIVOT_CODE_ANGLE_AT_CAD_RADIANS, 0, 0);
  }

  /** Stage 2 and stage 3 joint states for an elevator height h (continuous rigging), clamped to the CAD travel. */
  public static JointState[] splitElevator(double h, double hd, double hdd) {
    JointState stage2;
    JointState stage3;
    if (h <= CARRIAGE_TRAVEL_METERS) {
      stage2 = new JointState(0, 0, 0);
      stage3 = new JointState(h, hd, hdd);
    } else {
      stage2 = new JointState(h - CARRIAGE_TRAVEL_METERS, hd, hdd);
      stage3 = new JointState(CARRIAGE_TRAVEL_METERS, 0, 0);
    }
    return new JointState[] {
        clamp(stage2, GodzillaMassModel.ELEVATOR_STAGE_2_MIN_TRAVEL_METERS,
            GodzillaMassModel.ELEVATOR_STAGE_2_MAX_TRAVEL_METERS),
        clamp(stage3, GodzillaMassModel.ELEVATOR_STAGE_3_MIN_TRAVEL_METERS,
            GodzillaMassModel.ELEVATOR_STAGE_3_MAX_TRAVEL_METERS)};
  }

  private static JointState clamp(JointState js, double min, double max) {
    if (js.q() < min)
      return new JointState(min, 0, 0);
    if (js.q() > max)
      return new JointState(max, 0, 0);
    return js;
  }

  private static JointState pivot(double angle, double rate, double accel, double angleAtCad, double sign) {
    return new JointState(sign * (angle - angleAtCad), sign * rate, sign * accel);
  }

  /** Joint states for every node of the full model. */
  public static Map<Node, JointState> jointStates(GodzillaMassModel.Model m, MechanismStates s) {
    JointState[] elevator = splitElevator(s.elevatorMeters(), s.elevatorMetersPerSec(), s.elevatorMetersPerSecSq());
    Map<Node, JointState> map = new HashMap<>(8);
    map.put(m.elevatorStage2(), elevator[0]);
    map.put(m.elevatorStage3(), elevator[1]);
    map.put(m.endEffector(), pivot(s.endEffectorRadians(), s.endEffectorRadiansPerSec(),
        s.endEffectorRadiansPerSecSq(), END_EFFECTOR_CODE_ANGLE_AT_CAD_RADIANS, END_EFFECTOR_CODE_TO_MODEL_SIGN));
    map.put(m.intakePivot(), pivot(s.intakePivotRadians(), s.intakePivotRadiansPerSec(),
        s.intakePivotRadiansPerSecSq(), INTAKE_PIVOT_CODE_ANGLE_AT_CAD_RADIANS, INTAKE_PIVOT_CODE_TO_MODEL_SIGN));
    map.put(m.intakeCoralStopper(), JointState.ZERO); // L1 blocker: not tracked
    map.put(m.b2KrakenX44BrushlessMotor(), JointState.ZERO); // climber: stowed
    return map;
  }

  /**
   * The whole robot's mass in the chassis body: total mass at the chassis COM (0.150 m high), chassis inertia scaled by
   * mass, no joints. A robot that can't tip within the friction limit; the mass-model baseline for tests.
   */
  public static RobotMassModel lumpedChassisModel() {
    RigidBody c = GodzillaMassModel.CHASSIS;
    double k = GodzillaMassModel.TOTAL_MASS_KG / c.massKg;
    var I = c.inertiaBody;
    return new RobotMassModel(RigidBody.fromCad(GodzillaMassModel.TOTAL_MASS_KG, c.comBody,
        k * I.get(0, 0), k * I.get(1, 1), k * I.get(2, 2), k * I.get(0, 1), k * I.get(0, 2), k * I.get(1, 2)));
  }

  /**
   * Drive current limit the request plans with: the slip current (CTRE's torque-current cap for TorqueCurrentFOC) or
   * the stator limit if lower.
   */
  public static double driveCurrentLimitAmps(SwerveModuleConstants<?, ?, ?> module) {
    double limit = module.SlipCurrent;
    if (module.DriveMotorInitialConfigs instanceof com.ctre.phoenix6.configs.TalonFXConfiguration fx
        && fx.CurrentLimits.StatorCurrentLimitEnable) {
      limit = Math.min(limit, fx.CurrentLimits.StatorCurrentLimit);
    }
    return limit;
  }

  /** Wheel geometry in module order, from the drivetrain's module locations and the active module constants. */
  public static WheelGeometry wheelGeometry(Translation2d[] moduleLocations, SwerveModuleConstants<?, ?, ?> module) {
    int n = moduleLocations.length;
    double[] mu = new double[n];
    double[] stiffness = new double[n];
    for (int i = 0; i < n; i++) {
      mu[i] = WHEEL_MU;
      stiffness[i] = 1.0;
    }
    DriveMotor motor = new DriveMotor(TalonFXMotorType.KRAKEN_X60_FOC, module.DriveMotorGearRatio,
        module.WheelRadius, driveCurrentLimitAmps(module), 12.0);
    return new WheelGeometry(moduleLocations, mu, stiffness, motor, GodzillaMassModel.ORIGIN_HEIGHT_METERS);
  }
}
