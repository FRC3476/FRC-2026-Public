package first.robot;

import first.lib.util.ConcurrentTimeInterpolatableBuffer;
import first.lib.subsystems.VirtualSubsystem;
import first.lib.util.MathHelpers;
import first.lib.util.PoseUtils;
import first.robot.subsystems.endeffector.EndEffectorConstants;
import first.robot.field.FieldConstants;
import first.robot.field.FieldUtils;
import first.robot.field.ReefFace;
import first.robot.field.varc.BargeTagTracker;
import first.robot.field.varc.HPSTagTracker;
import first.robot.field.varc.ReefTagTracker;
import first.robot.field.varc.TargetAngleTracker;
import first.robot.subsystems.led.COColor;
import first.robot.subsystems.superstructure.CoralStateTracker;
import first.robot.subsystems.superstructure.SuperstructureState;
import first.robot.subsystems.vision.PoseObservation;
import first.robot.subsystems.vision.VisionFieldPoseEstimate;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Queue;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Consumer;
import java.util.function.IntSupplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;

// Use import "import first.robot.RobotState" instead of wpilib's RobotState

public class RobotState extends VirtualSubsystem {

  public enum ReefSide {
    A, B, C, D, E, F, NONE
  }

  public enum CoralBranch {
    RIGHT, LEFT, NONE
  }

  public enum ScoreLevel {
    L1, L2, L3, L4, BARGE, PROCESSOR, NONE
  }

  public enum AlgaeIntake {
    L2_ALGAE, L1_ALGAE, NONE
  }

  public enum CoralScoringMode {
    MANUAL, AUTO
  }

  public class ScorePosition {
    private ReefSide reefSide;
    private CoralBranch coralBranch;
    private ScoreLevel coralScoreLevel;
    private ScoreLevel algaeScoreLevel;
    private AlgaeIntake algaeIntake;

    public ScorePosition() {
      this.reefSide = ReefSide.NONE;
      this.coralBranch = CoralBranch.NONE;
      this.coralScoreLevel = ScoreLevel.L4;
      this.algaeIntake = AlgaeIntake.NONE;
      this.algaeScoreLevel = ScoreLevel.BARGE;
    }

    public ReefSide getReefSide() {
      return reefSide;
    }

    public CoralBranch getCoralBranch() {
      return coralBranch;
    }

    public ScoreLevel getCoralScoreLevel() {
      return coralScoreLevel;
    }

    public ScoreLevel getAlgaeScoreLevel() {
      return algaeScoreLevel;
    }

    public AlgaeIntake getAlgaeIntake() {
      return algaeIntake;
    }

    public void setReefSide(ReefSide reefSide) {
      this.reefSide = reefSide;
    }

    public void setBranchSide(CoralBranch coralBranch) {
      this.coralBranch = coralBranch;
    }

    public void setCoralScoreLevel(ScoreLevel scoreLevel) {
      this.coralScoreLevel = scoreLevel;
    }

    public void setAlgaeScoreLevel(ScoreLevel scoreLevel) {
      this.algaeScoreLevel = scoreLevel;
    }

    public void setAlgaeIntake(AlgaeIntake algaeIntake) {
      this.algaeIntake = algaeIntake;
    }
  }

  private ScorePosition storedScorePosition;

  public ScorePosition getStoredScorePosition() {
    return storedScorePosition;
  }

  public boolean isL1Mode() {
    return storedScorePosition.getCoralScoreLevel() == ScoreLevel.L1;
  }

  // private SuperstructureState fadeawayState;

  public SuperstructureState getSuperstructureScoreAimState() {
    if (hasAlgae()) {
      switch (storedScorePosition.getAlgaeScoreLevel()) {
        case BARGE:
          // fadeawayState = SuperstructureState.BARGE_AIM_CENTER;
          if (FieldUtils.facingBarge()) {
            return SuperstructureState.BARGE_AIM_FORWARD;
          }
          return SuperstructureState.BARGE_AIM_BACKWARD;
        case PROCESSOR:
          // fadeawayState = SuperstructureState.NONE;
          return SuperstructureState.PROCESSOR_AIM;
        default:
          return SuperstructureState.NONE;
      }
    } else {
      switch (storedScorePosition.getCoralScoreLevel()) {
        case L1:
          // fadeawayState = SuperstructureState.NONE;
          return SuperstructureState.L1_AIM;
        case L2:
          // fadeawayState = SuperstructureState.L2_FADEAWAY;
          return SuperstructureState.L2_AIM;
        case L3:
          // fadeawayState = SuperstructureState.L3_FADEAWAY;
          return SuperstructureState.L3_AIM;
        case L4:
          // fadeawayState = SuperstructureState.L4_FADEAWAY;
          return SuperstructureState.L4_AIM;
        default:
          return SuperstructureState.NONE;
      }
    }
  }

  public SuperstructureState getFadeawayState() {
    switch (currentState) {
      case L1_AIM:
        return SuperstructureState.L1_FADEAWAY;
      case L2_AIM:
        return SuperstructureState.L2_AIM;
      case L3_AIM:
        return SuperstructureState.L3_AIM;
      case L4_AIM:
        return SuperstructureState.L4_FADEAWAY;
      case BARGE_AIM_FORWARD:
      case BARGE_AIM_BACKWARD:
        return SuperstructureState.BARGE_AIM_CENTER;
      case PROCESSOR_AIM:
        return SuperstructureState.STOW;
      default:
        return SuperstructureState.NONE;
    }
  }

  // public Pose2d getScoringPose(){
  // switch (getStoredScorePosition().getReefSide()){
  // case A:
  // return FieldConstants.
  // case B:
  // return
  // case C:
  // return
  // case D:
  // return
  // case E:
  // return
  // case F:
  // return
  // default:
  // return
  // }
  // }

  private CoralScoringMode scoringMode;

  private static final String logRoot = "RobotState/";

  private static SuperstructureState currentState = SuperstructureState.NONE;
  private static SuperstructureState targetState = SuperstructureState.NONE;

  private static final Queue<PoseObservation> poseObservations = new LinkedBlockingQueue<>(20);

  private final Consumer<VisionFieldPoseEstimate> visionEstimateConsumer;

  private final RobotContainer robotContainer;

  private static Pose2d globalPose = Pose2d.ZERO;

  private static Pose2d visionPose;

  private static ReefTagTracker reefTracker = new ReefTagTracker();
  private static HPSTagTracker hpsTracker = new HPSTagTracker();
  private static BargeTagTracker bargeTracker = new BargeTagTracker();

  private static HashMap<ReefFace, SuperstructureState> algaeDescoreMap;

  private static boolean hasAlgae = false;

  private static final LoggedNetworkChooser<Integer> hasAlgaeOverride = new LoggedNetworkChooser<>(
      "/SmartDashboard/State Overrides/HasAlgae Override");

  private static boolean superstructureManualOverrideMode = false;

  private static boolean readyToScore = false;

  public RobotState(
      Consumer<VisionFieldPoseEstimate> visionEstimateConsumer, RobotContainer robotContainer) {
    this.visionEstimateConsumer = visionEstimateConsumer;
    this.robotContainer = robotContainer;
    fieldToRobot.addSample(0.0, Pose2d.ZERO);
    driveYawAngularVelocity.addSample(0.0, 0.0);

    hasAlgaeOverride.addDefault("Default", 0);
    hasAlgaeOverride.add("Has Algae", 1);
    hasAlgaeOverride.add("Has No Algae", 2);
    storedScorePosition = new ScorePosition();
    this.scoringMode = CoralScoringMode.MANUAL;
    algaeDescoreMap = new HashMap<ReefFace, SuperstructureState>();
    // fadeawayState = SuperstructureState.NONE;

    // AB faces = HIGH
    algaeDescoreMap.put(FieldConstants.blueReefAB, SuperstructureState.ALGAE_HIGH_INTAKE);
    algaeDescoreMap.put(FieldConstants.redReefAB, SuperstructureState.ALGAE_HIGH_INTAKE);

    // CD faces = LOW
    algaeDescoreMap.put(FieldConstants.blueReefCD, SuperstructureState.ALGAE_LOW_INTAKE);
    algaeDescoreMap.put(FieldConstants.redReefCD, SuperstructureState.ALGAE_LOW_INTAKE);

    // EF faces = HIGH
    algaeDescoreMap.put(FieldConstants.blueReefEF, SuperstructureState.ALGAE_HIGH_INTAKE);
    algaeDescoreMap.put(FieldConstants.redReefEF, SuperstructureState.ALGAE_HIGH_INTAKE);

    // GH faces = LOW
    algaeDescoreMap.put(FieldConstants.blueReefGH, SuperstructureState.ALGAE_LOW_INTAKE);
    algaeDescoreMap.put(FieldConstants.redReefGH, SuperstructureState.ALGAE_LOW_INTAKE);

    // IJ faces = HIGH
    algaeDescoreMap.put(FieldConstants.blueReefIJ, SuperstructureState.ALGAE_HIGH_INTAKE);
    algaeDescoreMap.put(FieldConstants.redReefIJ, SuperstructureState.ALGAE_HIGH_INTAKE);

    // KL faces = LOW
    algaeDescoreMap.put(FieldConstants.blueReefKL, SuperstructureState.ALGAE_LOW_INTAKE);
    algaeDescoreMap.put(FieldConstants.redReefKL, SuperstructureState.ALGAE_LOW_INTAKE);
  }

  public CoralScoringMode getCoralScoringMode() {
    return scoringMode;
  }

  public void setScoringModeManual() {
    this.scoringMode = CoralScoringMode.MANUAL;
  }

  public void setScoringModeAuto() {
    this.scoringMode = CoralScoringMode.AUTO;
  }

  public SuperstructureState getAlgaeDescoreSuperstructureState() {
    switch (storedScorePosition.getAlgaeIntake()) {
      case L1_ALGAE:
        return SuperstructureState.ALGAE_LOW_INTAKE;
      case L2_ALGAE:
        return SuperstructureState.ALGAE_HIGH_INTAKE;
      default:
        return algaeDescoreMap.get(FieldUtils.getClosestReef());
    }
  }

  public void offsetRight() {
    Constants.kAlignOffset += 1.0;
  }

  public void offsetLeft() {
    Constants.kAlignOffset -= 1.0;
  }

  public void offsetForward() {
    Constants.kAlignOffsetFB += 1.0;
  }

  public void offsetBackward() {
    Constants.kAlignOffsetFB -= 1.0;
  }

  public void offsetZero() {
    Constants.kAlignOffset = 0;
    Constants.kAlignOffsetFB = 0;
  }

  private static List<TargetAngleTracker> autoAlignmentTrackers = List.of(RobotState.hpsTracker,
      RobotState.reefTracker);

  private static COColor ledState = COColor.kCOOrangePure;

  public static void offerVisionObservation(PoseObservation observation) {
    RobotState.poseObservations.offer(observation);
  }

  public static boolean getSuperstructureManualOverrideMode() {
    return superstructureManualOverrideMode;
  }

  public static void toggleSuperstructureManualOverrideMode() {
    superstructureManualOverrideMode = !superstructureManualOverrideMode;
  }

  public static Queue<PoseObservation> getVisionObservations() {
    return RobotState.poseObservations;
  }

  public static void updateGlobalPose(Pose2d pose) {
    RobotState.globalPose = pose;
  }

  public static Pose2d getGlobalPose() {
    return RobotState.globalPose;
  }

  public static void setSuperstructureState(SuperstructureState state) {
    currentState = state;
  }

  public static SuperstructureState getSuperstructureState() {
    return currentState;
  }

  public static void setSuperstructureTargetState(SuperstructureState state) {
    targetState = state;
  }

  public static SuperstructureState getSuperstructureTargetState() {
    return targetState;
  }

  public static boolean isReadyToScore() {
    return readyToScore;
  }

  public static void setReadyToScore(boolean ready) {
    readyToScore = ready;
  }

  public static Trigger onTeamSide() {
    return new Trigger(
        () -> FieldUtils.getAlliance() == Alliance.BLUE
            ? getGlobalPose().getX() < FieldConstants.fieldLength / 2.0
            : getGlobalPose().getX() > FieldConstants.fieldLength / 2.0);
  }

  public static Rotation2d getRotationToClosestReef() {
    return RobotState.reefTracker.getRotationTarget();
  }

  public static Rotation2d getRotationToClosestHPS() {
    return RobotState.hpsTracker.getRotationTarget();
  }

  public static Rotation2d getRotationToClosestBarge() {
    return RobotState.bargeTracker.getRotationTarget();
  }

  public static double getDistanceMetersFromClosestHPS() {
    return RobotState.hpsTracker.getDistanceMeters();
  }

  public static Trigger humanPlayerShouldThrow() {
    return new Trigger(
        () -> PoseUtils.getPerpendicularError(
            RobotState.getGlobalPose(), FieldUtils.getClosestHPSTag().pose().toPose2d()) < 0.5);
  }

  public static Trigger finishedBargeScoringForward() {
    return new Trigger(
        () -> getSuperstructureState() == SuperstructureState.BARGE_AIM_FORWARD && !hasAlgae());
  }

  public static Trigger finishedBargeScoringBackward() {
    return new Trigger(
        () -> getSuperstructureState() == SuperstructureState.BARGE_AIM_BACKWARD && !hasAlgae());
  }

  public static TargetAngleTracker getClosestAlignmentTracker() {
    return autoAlignmentTrackers.stream()
        .reduce((a, b) -> a.getDistanceMeters() < b.getDistanceMeters() ? a : b)
        .get();
  }

  @AutoLogOutput(key = "RobotState/Has Algae?")
  public static boolean hasAlgae() {
    if (hasAlgaeOverride.getSelected() == 1) {
      return true;
    } else if (hasAlgaeOverride.getSelected() == 2) {
      return false;
    }
    return hasAlgae;
  }

  public static void setHasAlgae(boolean input) {
    hasAlgae = input;
  }

  @AutoLogOutput(key = "RobotState/Clears Reef?")
  public boolean endEffectorClearsReef() {
    Pose2d endEffectorPose = getGlobalPose()
        .plus(
            new Transform2d(
                new Translation2d(-EndEffectorConstants.FULLY_EXTENDED_DISTANCE_METERS, 0.0),
                Rotation2d.ZERO));
    Logger.recordOutput("RobotState/Reef Clearance/EEPose", endEffectorPose);
    double endEffectorToLeft = endEffectorPose
        .minus(FieldUtils.getClosestReef().leftPole.getPose())
        .getTranslation()
        .getNorm();
    double endEffectorToRight = endEffectorPose
        .minus(FieldUtils.getClosestReef().rightPole.getPose())
        .getTranslation()
        .getNorm();

    Pose2d reefFace = FieldUtils.getClosestReef().getPose();

    Translation2d reefFaceToRobot = getGlobalPose().minus(reefFace).getTranslation();
    Logger.recordOutput("RobotState/Reef Clearance/reefFaceToRobot", reefFaceToRobot);
    Translation2d reefFaceToEndEffector = endEffectorPose.minus(reefFace).getTranslation();
    Logger.recordOutput("RobotState/Reef Clearance/reefFaceToEE", reefFaceToEndEffector);
    Translation2d outFromReefFace = new Translation2d(reefFace.getRotation().getCos(), reefFace.getRotation().getSin());
    Logger.recordOutput("RobotState/Reef Clearance/outFromReefFace", outFromReefFace);

    double reefToRobotDotProduct = MathHelpers.dotProduct(reefFaceToRobot, outFromReefFace);
    Logger.recordOutput("RobotState/Reef Clearance/ReefToRobotDot", reefToRobotDotProduct);
    double reefToEndEffectorDotProduct = MathHelpers.dotProduct(reefFaceToEndEffector, outFromReefFace);
    Logger.recordOutput(
        "RobotState/Reef Clearance/ReefToEndEffectorDot", reefToEndEffectorDotProduct);
    boolean endEffectorIntersectsReef = reefToRobotDotProduct * reefToEndEffectorDotProduct < 0;
    Logger.recordOutput("RobotState/Reef Clearance/EEIntersectsReef", endEffectorIntersectsReef);

    boolean endEffectorClearsPoles = endEffectorToLeft > EndEffectorConstants.END_EFFECTOR_POLES_CLEARANCE_METERS
        && endEffectorToRight > EndEffectorConstants.END_EFFECTOR_POLES_CLEARANCE_METERS;
    Logger.recordOutput("RobotState/Reef Clearance/EEClearsPoles", endEffectorClearsPoles);

    return !endEffectorIntersectsReef && endEffectorClearsPoles;
  }

  @AutoLogOutput(key = "RobotState/Safe to Stow?")
  public boolean isSafeToStow() {
    return endEffectorClearsReef()
        || (robotContainer.getEndEffector().getCurrentPivotPosition() < 0);
  }

  @AutoLogOutput(key = "RobotState/Safe to Raise?")
  public boolean isSafeToRaise() {
    return endEffectorClearsReef();
  }

  public static final double LOOKBACK_TIME = 1.0;

  // State of robot.

  // Kinematic Frames
  // Robot's pose in field coordinates over time
  private final ConcurrentTimeInterpolatableBuffer<Pose2d> fieldToRobot = ConcurrentTimeInterpolatableBuffer
      .createBuffer(LOOKBACK_TIME);
  // Current robot-relative chassis speeds (measured from encoders)
  private final AtomicReference<ChassisVelocities> measuredRobotRelativeChassisVelocities = new AtomicReference<>(
      new ChassisVelocities());
  // Current field-relative chassis speeds (measured from encoders)
  private final AtomicReference<ChassisVelocities> measuredFieldRelativeChassisVelocities = new AtomicReference<>(
      new ChassisVelocities());
  // Desired robot-relative chassis speeds (set by control systems)
  private final AtomicReference<ChassisVelocities> desiredRobotRelativeChassisVelocities = new AtomicReference<>(
      new ChassisVelocities());
  // Desired field-relative chassis speeds (set by control systems)
  private final AtomicReference<ChassisVelocities> desiredFieldRelativeChassisVelocities = new AtomicReference<>(
      new ChassisVelocities());
  private final AtomicReference<ChassisVelocities> fusedFieldRelativeChassisVelocities = new AtomicReference<>(
      new ChassisVelocities());

  private final AtomicInteger iteration = new AtomicInteger(0);

  private double lastUsedMegatagTimestamp = 0;
  private Pose2d lastUsedMegatagPose = Pose2d.ZERO;
  private final ConcurrentTimeInterpolatableBuffer<Double> driveYawAngularVelocity = ConcurrentTimeInterpolatableBuffer
      .createDoubleBuffer(LOOKBACK_TIME);
  private final ConcurrentTimeInterpolatableBuffer<Double> driveRollAngularVelocity = ConcurrentTimeInterpolatableBuffer
      .createDoubleBuffer(LOOKBACK_TIME);
  private final ConcurrentTimeInterpolatableBuffer<Double> drivePitchAngularVelocity = ConcurrentTimeInterpolatableBuffer
      .createDoubleBuffer(LOOKBACK_TIME);

  private final ConcurrentTimeInterpolatableBuffer<Double> drivePitchRads = ConcurrentTimeInterpolatableBuffer
      .createDoubleBuffer(LOOKBACK_TIME);
  private final ConcurrentTimeInterpolatableBuffer<Double> driveRollRads = ConcurrentTimeInterpolatableBuffer
      .createDoubleBuffer(LOOKBACK_TIME);
  private final ConcurrentTimeInterpolatableBuffer<Double> accelX = ConcurrentTimeInterpolatableBuffer
      .createDoubleBuffer(LOOKBACK_TIME);
  private final ConcurrentTimeInterpolatableBuffer<Double> accelY = ConcurrentTimeInterpolatableBuffer
      .createDoubleBuffer(LOOKBACK_TIME);

  private final AtomicBoolean enablePathCancel = new AtomicBoolean(false);

  private double autoStartTime;

  private Optional<Pose2d> trajectoryTargetPose = Optional.empty();
  private Optional<Pose2d> trajectoryCurrentPose = Optional.empty();

  public void setAutoStartTime(double timestamp) {
    autoStartTime = timestamp;
  }

  public double getAutoStartTime() {
    return autoStartTime;
  }

  public void enablePathCancel() {
    enablePathCancel.set(true);
  }

  public void disablePathCancel() {
    enablePathCancel.set(false);
  }

  public boolean getPathCancel() {
    return enablePathCancel.get();
  }

  public void addOdometryMeasurement(double timestamp, Pose2d pose) {
    fieldToRobot.addSample(timestamp, pose);
  }

  public void incrementIterationCount() {
    iteration.incrementAndGet();
  }

  public int getIteration() {
    return iteration.get();
  }

  public IntSupplier getIterationSupplier() {
    return () -> getIteration();
  }

  public void addDriveMotionMeasurements(
      double timestamp,
      double angularRollRadsPerS,
      double angularPitchRadsPerS,
      double angularYawRadsPerS,
      double pitchRads,
      double rollRads,
      double accelX,
      double accelY,
      ChassisVelocities desiredRobotRelativeChassisVelocities,
      ChassisVelocities desiredFieldRelativeSpeeds,
      ChassisVelocities measuredSpeeds,
      ChassisVelocities measuredFieldRelativeSpeeds,
      ChassisVelocities fusedFieldRelativeSpeeds) {
    this.driveRollAngularVelocity.addSample(timestamp, angularRollRadsPerS);
    this.drivePitchAngularVelocity.addSample(timestamp, angularPitchRadsPerS);
    this.driveYawAngularVelocity.addSample(timestamp, angularYawRadsPerS);
    this.drivePitchRads.addSample(timestamp, pitchRads);
    this.driveRollRads.addSample(timestamp, rollRads);
    this.accelY.addSample(timestamp, accelY);
    this.accelX.addSample(timestamp, accelX);
    this.desiredRobotRelativeChassisVelocities.set(desiredRobotRelativeChassisVelocities);
    this.desiredFieldRelativeChassisVelocities.set(desiredFieldRelativeSpeeds);
    this.measuredRobotRelativeChassisVelocities.set(measuredSpeeds);
    this.measuredFieldRelativeChassisVelocities.set(measuredFieldRelativeSpeeds);
    this.fusedFieldRelativeChassisVelocities.set(fusedFieldRelativeSpeeds);
  }

  public Map.Entry<Double, Pose2d> getLatestFieldToRobot() {
    return fieldToRobot.getLatest();
  }

  /**
   * Predicts robot's future pose based on current velocity.
   *
   * @param lookaheadTimeS How far ahead to predict (seconds)
   * @return Predicted pose
   */
  public Pose2d getPredictedFieldToRobot(double lookaheadTimeS) {
    var maybeFieldToRobot = getLatestFieldToRobot();
    Pose2d fieldToRobot = maybeFieldToRobot == null ? Pose2d.ZERO : maybeFieldToRobot.getValue();
    var delta = getLatestRobotRelativeChassisSpeed();
    delta = delta.times(lookaheadTimeS);
    return fieldToRobot.plus(new Twist2d(delta.vx, delta.vy, delta.omega).exp());
  }

  /**
   * Like getPredictedFieldToRobot but caps negative velocities to zero. Used for non-holonomic path planning.
   */
  public Pose2d getPredictedCappedFieldToRobot(double lookaheadTimeS) {
    var maybeFieldToRobot = getLatestFieldToRobot();
    Pose2d fieldToRobot = maybeFieldToRobot == null ? Pose2d.ZERO : maybeFieldToRobot.getValue();
    var delta = getLatestRobotRelativeChassisSpeed();
    delta = delta.times(lookaheadTimeS);
    return fieldToRobot.plus(
        new Twist2d(Math.max(0.0, delta.vx), Math.max(0.0, delta.vy), delta.omega).exp());
  }

  public Optional<Pose2d> getFieldToRobot(double timestamp) {
    return fieldToRobot.getSample(timestamp);
  }

  public ChassisVelocities getLatestMeasuredFieldRelativeChassisVelocities() {
    return measuredFieldRelativeChassisVelocities.get();
  }

  public ChassisVelocities getLatestRobotRelativeChassisSpeed() {
    return measuredRobotRelativeChassisVelocities.get();
  }

  public ChassisVelocities getLatestDesiredRobotRelativeChassisVelocities() {
    return desiredRobotRelativeChassisVelocities.get();
  }

  public ChassisVelocities getLatestDesiredFieldRelativeChassisSpeed() {
    return desiredFieldRelativeChassisVelocities.get();
  }

  public ChassisVelocities getLatestFusedFieldRelativeChassisSpeed() {
    return fusedFieldRelativeChassisVelocities.get();
  }

  public ChassisVelocities getLatestFusedRobotRelativeChassisSpeed() {
    var speeds = getLatestRobotRelativeChassisSpeed();
    speeds.omega = getLatestFusedFieldRelativeChassisSpeed().omega;
    return speeds;
  }

  public static void setLedState(COColor state) {
    RobotState.ledState = state;
  }

  public static COColor getLedState() {
    return RobotState.ledState;
  }

  private Optional<Double> getMaxAbsValueInRange(
      ConcurrentTimeInterpolatableBuffer<Double> buffer, double minTime, double maxTime) {
    var submap = buffer.getInternalBuffer().subMap(minTime, maxTime).values();
    var max = submap.stream().max(Double::compare);
    var min = submap.stream().min(Double::compare);
    if (max.isEmpty() || min.isEmpty())
      return Optional.empty();
    if (Math.abs(max.get()) >= Math.abs(min.get()))
      return max;
    else
      return min;
  }

  public Optional<Double> getMaxAbsDriveYawAngularVelocityInRange(double minTime, double maxTime) {
    // Gyro yaw rate not set in sim.
    if (Robot.isReal())
      return getMaxAbsValueInRange(driveYawAngularVelocity, minTime, maxTime);
    return Optional.of(measuredRobotRelativeChassisVelocities.get().omega);
  }

  public Optional<Double> getMaxAbsDrivePitchAngularVelocityInRange(
      double minTime, double maxTime) {
    return getMaxAbsValueInRange(drivePitchAngularVelocity, minTime, maxTime);
  }

  public Optional<Double> getMaxAbsDriveRollAngularVelocityInRange(double minTime, double maxTime) {
    return getMaxAbsValueInRange(driveRollAngularVelocity, minTime, maxTime);
  }

  public void updateMegatagEstimate(VisionFieldPoseEstimate megatagEstimate) {
    lastUsedMegatagTimestamp = megatagEstimate.getTimestampSeconds();
    lastUsedMegatagPose = megatagEstimate.getVisionRobotPoseMeters();
    visionPose = megatagEstimate.getVisionRobotPoseMeters();
    Logger.recordOutput("RobotState/Vision Pose", visionPose);
    visionEstimateConsumer.accept(megatagEstimate);
  }

  public static Pose2d getVisionPose() {
    return visionPose;
  }

  public double lastUsedMegatagTimestamp() {
    return lastUsedMegatagTimestamp;
  }

  public Pose2d lastUsedMegatagPose() {
    return lastUsedMegatagPose;
  }

  public boolean isRedAlliance() {
    return MatchState.getAlliance().isPresent()
        && MatchState.getAlliance().equals(Optional.of(Alliance.RED));
  }

  public void updateLogger() {
    if (this.driveYawAngularVelocity.getInternalBuffer().lastEntry() != null) {
      Logger.recordOutput(
          "RobotState/YawAngularVelocity",
          this.driveYawAngularVelocity.getInternalBuffer().lastEntry().getValue());
    }
    if (this.driveRollAngularVelocity.getInternalBuffer().lastEntry() != null) {
      Logger.recordOutput(
          "RobotState/RollAngularVelocity",
          this.driveRollAngularVelocity.getInternalBuffer().lastEntry().getValue());
    }
    if (this.drivePitchAngularVelocity.getInternalBuffer().lastEntry() != null) {
      Logger.recordOutput(
          "RobotState/PitchAngularVelocity",
          this.drivePitchAngularVelocity.getInternalBuffer().lastEntry().getValue());
    }
    if (this.drivePitchRads.getInternalBuffer().lastEntry() != null) {
      Logger.recordOutput(
          "RobotState/PitchRads", this.drivePitchRads.getInternalBuffer().lastEntry().getValue());
    }
    if (this.driveRollRads.getInternalBuffer().lastEntry() != null) {
      Logger.recordOutput(
          "RobotState/RollRads", this.driveRollRads.getInternalBuffer().lastEntry().getValue());
    }
    if (this.accelX.getInternalBuffer().lastEntry() != null) {
      Logger.recordOutput(
          "RobotState/AccelX", this.accelX.getInternalBuffer().lastEntry().getValue());
    }
    if (this.accelY.getInternalBuffer().lastEntry() != null) {
      Logger.recordOutput(
          "RobotState/AccelY", this.accelY.getInternalBuffer().lastEntry().getValue());
    }
    Logger.recordOutput(
        "RobotState/DesiredChassisSpeedFieldFrame", getLatestDesiredFieldRelativeChassisSpeed());
    Logger.recordOutput(
        "RobotState/DesiredChassisSpeedRobotFrame",
        getLatestDesiredRobotRelativeChassisVelocities());
    Logger.recordOutput(
        "RobotState/MeasuredChassisSpeedFieldFrame",
        getLatestMeasuredFieldRelativeChassisVelocities());
    Logger.recordOutput(
        "RobotState/FusedChassisSpeedFieldFrame", getLatestFusedFieldRelativeChassisSpeed());

    // // Add mechanism logging
    // Logger.recordOutput("RobotState/ElevatorHeightMeters",
    // getElevatorHeightMeters());
    // Logger.recordOutput("RobotState/WristRadians", getWristRadians());
    // Logger.recordOutput("RobotState/IntakeRollerRotations",
    // getIntakeRollerRotations());
    // Logger.recordOutput("RobotState/CoralRollerRotations",
    // getClawRollerRotations());

    // Add LED state logging
    COColor currentLEDState = getLedState();
    Logger.recordOutput(
        "RobotState/LEDState",
        String.format(
            "R:%d G:%d B:%d", currentLEDState.red, currentLEDState.green, currentLEDState.blue));
  }

  private final AtomicReference<Optional<Integer>> exclusiveTag = new AtomicReference<>(Optional.empty());

  public void setExclusiveTag(int id) {
    exclusiveTag.set(Optional.of(id));
  }

  public void clearExclusiveTag() {
    exclusiveTag.set(Optional.empty());
  }

  public Optional<Integer> getExclusiveTag() {
    return exclusiveTag.get();
  }

  public void setTrajectoryTargetPose(Pose2d pose) {
    trajectoryTargetPose = Optional.of(pose);
  }

  public Optional<Pose2d> getTrajectoryTargetPose() {
    return trajectoryTargetPose;
  }

  public void setTrajectoryCurrentPose(Pose2d pose) {
    trajectoryCurrentPose = Optional.of(pose);
  }

  public Optional<Pose2d> getTrajectoryCurrentPose() {
    return trajectoryCurrentPose;
  }

  @Override
  public void periodic() {}

  /** After the scheduler, as before the move to VirtualSubsystem. */
  @Override
  public void periodicAfterScheduler() {
    updateGlobalPose(fieldToRobot.getLatest().getValue());

    Logger.recordOutput("Robot Pose", getGlobalPose());
    Logger.recordOutput("Coral State Tracker", CoralStateTracker.getCurrentPosition());
    Logger.recordOutput(
        "StoredSuperstructureState/Coral Score Level", storedScorePosition.getCoralScoreLevel());
    Logger.recordOutput(
        "StoredSuperstructureState/Algae Score Level", storedScorePosition.getAlgaeScoreLevel());
    Logger.recordOutput("isL1Mode", isL1Mode());
    Logger.recordOutput(
        "StoredSuperstructureState/Branch Side", storedScorePosition.getCoralBranch());
    Logger.recordOutput("StoredSuperstructureState/Reef Side", storedScorePosition.getReefSide());
    Logger.recordOutput("StoredSuperstructureState/Output", getSuperstructureScoreAimState());
    Logger.recordOutput("SuperstructureManualOverride", getSuperstructureManualOverrideMode());
    Logger.recordOutput("Ready to Score?", readyToScore);

    // updateLogger();

    {
      reefTracker.update();

      String calcLogRoot = logRoot + "Reef/";
      Logger.recordOutput(calcLogRoot + "ClosestTag", FieldUtils.getClosestReef().tag);
      Logger.recordOutput(
          calcLogRoot + "TargetAngleDeg", reefTracker.getRotationTarget().getDegrees());
      Logger.recordOutput(
          calcLogRoot + "TargetAngleRad", reefTracker.getRotationTarget().getRadians());
      Logger.recordOutput(calcLogRoot + "Left Pole", FieldUtils.getClosestReef().leftPole);
      Logger.recordOutput(calcLogRoot + "Right Pole", FieldUtils.getClosestReef().rightPole);
    }

    {
      hpsTracker.update();

      String calcLogRoot = logRoot + "HPS/";
      Logger.recordOutput(calcLogRoot + "Closest Tag", FieldUtils.getClosestHPSTag());
      Logger.recordOutput(calcLogRoot + "Distance", RobotState.hpsTracker.getDistanceMeters());
      Logger.recordOutput(
          calcLogRoot + "TargetAngleDeg", hpsTracker.getRotationTarget().getDegrees());
      Logger.recordOutput(
          calcLogRoot + "TargetAngleRad", hpsTracker.getRotationTarget().getRadians());
    }

    {
      bargeTracker.update();

      String calcLogRoot = logRoot + "Barge/";
      Logger.recordOutput(
          calcLogRoot + "TargetAngleDeg", hpsTracker.getRotationTarget().getDegrees());
      Logger.recordOutput(
          calcLogRoot + "TargetAngleRad", hpsTracker.getRotationTarget().getRadians());
    }

    {
      String calcLogRoot = logRoot + "ClosestAlignment/";
      Logger.recordOutput(
          calcLogRoot + "Type", getClosestAlignmentTracker().getClass().getSimpleName());
    }
  }

  @Override
  public void simulationPeriodic() {}
}
