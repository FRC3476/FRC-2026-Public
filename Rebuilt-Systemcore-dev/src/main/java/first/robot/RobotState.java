package first.robot;

import java.util.Map;
import java.util.Optional;
import java.util.OptionalInt;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.util.Color;

import first.lib.time.RobotTime;
import first.lib.util.COColor;
import first.lib.util.ConcurrentTimeInterpolatableBuffer;
import first.lib.util.LoggedTunableNumber;
import first.robot.gameutil.FieldConstants;
import first.robot.gameutil.FieldUtils;
import first.robot.subsystems.shooter.ShooterConstants;

public class RobotState {

  private static final AtomicReference<Pose2d> latestVisionPose = new AtomicReference<>(Pose2d.ZERO);
  private static final AtomicReference<Double> latestVisionTimestamp = new AtomicReference<>(
      RobotTime.getTimestampSeconds());

  public static boolean isDoneShooting = false;
  public static boolean autoCutoff = false;
  public static boolean isSafeUnderTrench = false;

  public static boolean spinUpDisabled = !ShooterConstants.PRE_SPIN_DEFAULT_ENABLED;

  public static void toggleSpinUpDisabled() {
    spinUpDisabled = !spinUpDisabled;
  }

  public static boolean preSpinAllowed() {
    return !spinUpDisabled; // && !ConfigConstants.tuningMode;
  }

  public static void updateVisionPose(Pose2d pose, double timestamp) {
    latestVisionPose.set(pose);
    latestVisionTimestamp.set(timestamp);
  }

  public static Optional<Pose2d> getVisionPose(double thresholdSeconds) {
    if (RobotTime.getTimestampSeconds() - latestVisionTimestamp.get() < thresholdSeconds) {
      return Optional.of(latestVisionPose.get());
    }
    return Optional.empty();
  }

  public static Optional<Pose2d> getVisionPose() {
    return getVisionPose(Double.MAX_VALUE);
  }

  public static final double LOOKBACK_TIME = 1.0;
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
  private final AtomicReference<ChassisVelocities> sotmSetpointFieldRelativeSpeeds = new AtomicReference<>(
      new ChassisVelocities());
  private double goalTangentialSpeedMetersPerSecond = 0.0;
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
  private static final AtomicReference<Pose2d> globalPose = new AtomicReference<>(Pose2d.ZERO);

  public static final LoggedTunableNumber autoMaxVelocity = new LoggedTunableNumber("Auto/maxVelo", 4); // m/s
  public static final LoggedTunableNumber autoMaxAccel = new LoggedTunableNumber("Auto/maxAccel", 200); // m/s^2
  public static final LoggedTunableNumber autoMaxRotationalVelocity = new LoggedTunableNumber("Auto/maxRotationalVelo",
      10000.0000); // deg/s
  public static final LoggedTunableNumber autoMaxRotationalAccel = new LoggedTunableNumber("Auto/maxRotationalAccel",
      10000.0000); // deg/s^2

  public static Pose2d getGlobalPose() {
    return globalPose.get();
  }

  public static void updateGlobalPose(Pose2d pose) {
    globalPose.set(pose);
  }

  public static boolean isInTrench() {
    return FieldConstants.Trench.trenchArmBlueLeft.contains(getGlobalPose().getX(), getGlobalPose().getY())
        || FieldConstants.Trench.trenchArmBlueRight.contains(getGlobalPose().getX(), getGlobalPose().getY())
        || FieldConstants.Trench.trenchArmRedLeft.contains(getGlobalPose().getX(), getGlobalPose().getY())
        || FieldConstants.Trench.trenchArmRedRight.contains(getGlobalPose().getX(), getGlobalPose().getY());
  }

  public static boolean isInScoringZone() {
    return FieldConstants.ScoringZones.scoringZoneBlue.contains(getGlobalPose().getX(), getGlobalPose().getY())
        || FieldConstants.ScoringZones.scoringZoneRed.contains(getGlobalPose().getX(), getGlobalPose().getY());
  }

  public static BooleanSupplier isInPreSpinUpZone() {
    return () -> FieldConstants.ScoringZones.spinUpZoneBlue.contains(getGlobalPose().getX(), getGlobalPose().getY())
        || FieldConstants.ScoringZones.spinUpZoneRed.contains(getGlobalPose().getX(), getGlobalPose().getY());
  }

  public static boolean isInDepot() {
    return FieldConstants.Depot.depotBlue.contains(getGlobalPose().getX(), getGlobalPose().getY())
        || FieldConstants.Depot.depotRed.contains(getGlobalPose().getX(), getGlobalPose().getY());
  }

  public static boolean isOnBumps() {
    return FieldConstants.Bumps.bumpBlueLeft.contains(getGlobalPose().getX(), getGlobalPose().getY())
        || FieldConstants.Bumps.bumpBlueRight.contains(getGlobalPose().getX(), getGlobalPose().getY())
        || FieldConstants.Bumps.bumpRedLeft.contains(getGlobalPose().getX(), getGlobalPose().getY())
        || FieldConstants.Bumps.bumpRedRight.contains(getGlobalPose().getX(), getGlobalPose().getY());
  }

  public static boolean isNearBumps() {
    return FieldConstants.ExtendedBumps.extendedBumpBlueLeft.contains(getGlobalPose().getX(), getGlobalPose().getY())
        || FieldConstants.ExtendedBumps.extendedBumpBlueRight.contains(getGlobalPose().getX(), getGlobalPose().getY())
        || FieldConstants.ExtendedBumps.extendedBumpRedLeft.contains(getGlobalPose().getX(), getGlobalPose().getY())
        || FieldConstants.ExtendedBumps.extendedBumpRedRight.contains(getGlobalPose().getX(), getGlobalPose().getY());
  }

  public static boolean isOnLeftSideAllianceRelative() {
    if (FieldUtils.isBlueAlliance()) {
      return getGlobalPose().getY() > FieldConstants.fieldWidthMeters / 2;
    } else {
      return getGlobalPose().getY() < FieldConstants.fieldWidthMeters / 2;
    }
  }

  public static boolean isInAllianceZone() {
    if (FieldUtils.isBlueAlliance()) {
      return FieldConstants.blueAllianceZone.contains(getGlobalPose().getX(), getGlobalPose().getY());
    } else {
      return FieldConstants.redAllianceZone.contains(getGlobalPose().getX(), getGlobalPose().getY());
    }
  }

  public static Translation2d getPassingTarget() {
    Translation2d target = new Translation2d();
    if (isOnLeftSideAllianceRelative()) {
      target = FieldConstants.LeftShooting;
    } else {
      target = FieldConstants.RightShooting;
    }
    if (!FieldUtils.isBlueAlliance()) {
      target = FieldConstants.rotateAroundCenter(target);
    }
    Logger.recordOutput("Drive/PassingTarget", target);

    return target;
  }

  public static void setIsSafeUnderTrench(RobotContainer container) {
    isSafeUnderTrench = container.getBox().isBoxStowed() && container.getHood().isHoodDown();
  }

  public static boolean willCrossBumpInTheFuture(Pose2d futurePose) {
    // Use in conjunction with isNearBumps to not activate while going under trench
    double blueBump = FieldConstants.hubCenterToAllianceWall;
    double redBump = FieldConstants.fieldLengthMeters - FieldConstants.hubCenterToAllianceWall;
    if (getGlobalPose().getX() > blueBump && futurePose.getX() < blueBump) {

      return true;
    }
    if (getGlobalPose().getX() < blueBump && futurePose.getX() > blueBump) {

      return true;
    }
    if (getGlobalPose().getX() > redBump && futurePose.getX() < redBump) {

      return true;
    }

    if (getGlobalPose().getX() < redBump && futurePose.getX() > redBump) {
      return true;
    }
    return false; // temp
  }

  public void addOdometryMeasurement(double timestamp, Pose2d pose) {
    fieldToRobot.addSample(timestamp, pose);
  }

  public void setRobotToHubTangentialSpeed(double speedMetersPerSecond) {
    this.goalTangentialSpeedMetersPerSecond = speedMetersPerSecond;
  }

  public double getRobotToHubTangentialSpeed() {
    return this.goalTangentialSpeedMetersPerSecond;
  }

  public void addDriveMotionMeasurements(double timestamp, double angularRollRadsPerS, double angularPitchRadsPerS,
      double angularYawRadsPerS, double pitchRads, double rollRads, double accelX, double accelY,
      ChassisVelocities desiredRobotRelativeChassisVelocities, ChassisVelocities desiredFieldRelativeSpeeds,
      ChassisVelocities measuredSpeeds, ChassisVelocities measuredFieldRelativeSpeeds,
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
    return fieldToRobot.plus(new Twist2d(Math.max(0.0, delta.vx), Math.max(0.0, delta.vy), delta.omega).exp());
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

  public void setSotmSetpointVelocity(ChassisVelocities speeds) {
    sotmSetpointFieldRelativeSpeeds.set(speeds);
  }

  public ChassisVelocities getSotmSetpointVelocity() {
    return sotmSetpointFieldRelativeSpeeds.get();
  }

  public ChassisVelocities getLatestFusedFieldRelativeChassisSpeed() {
    return fusedFieldRelativeChassisVelocities.get();
  }

  public ChassisVelocities getLatestFusedRobotRelativeChassisSpeed() {
    var speeds = getLatestRobotRelativeChassisSpeed();
    speeds.omega = getLatestFusedFieldRelativeChassisSpeed().omega;
    return speeds;
  }

  private static final AtomicReference<COColor> rightLedState = new AtomicReference<>(COColor.CO_ORANGE_PURE);

  public static void setRightLedState(COColor state) {
    rightLedState.set(state);
  }

  public static COColor getRightLedState() {
    return rightLedState.get();
  }

  private static final AtomicReference<COColor> leftLedState = new AtomicReference<>(COColor.CO_ORANGE_PURE);

  public static void setLeftLedState(COColor state) {
    leftLedState.set(state);
  }

  public static COColor getLeftLedState() {
    return leftLedState.get();
  }

  // WPILib RobotState and DriverStationBackend wrappers
  public static boolean isEnabled() {
    return org.wpilib.driverstation.RobotState.isEnabled();
  }

  public static boolean isDisabled() {
    return org.wpilib.driverstation.RobotState.isDisabled();
  }

  public static boolean isEStopped() {
    return org.wpilib.driverstation.RobotState.isEStopped();
  }

  public static boolean isAutonomous() {
    return org.wpilib.driverstation.RobotState.isAutonomous();
  }

  public static boolean isAutonomousEnabled() {
    return org.wpilib.driverstation.RobotState.isAutonomousEnabled();
  }

  public static boolean isTeleop() {
    return org.wpilib.driverstation.RobotState.isTeleop();
  }

  public static boolean isTeleopEnabled() {
    return org.wpilib.driverstation.RobotState.isTeleopEnabled();
  }

  public static boolean isUtility() {
    return org.wpilib.driverstation.RobotState.isUtility();
  }

  public static boolean isUtilityEnabled() {
    return org.wpilib.driverstation.RobotState.isUtilityEnabled();
  }

  public static boolean isDSAttached() {
    return org.wpilib.driverstation.RobotState.isDSAttached();
  }

  public static boolean isFMSAttached() {
    return org.wpilib.driverstation.RobotState.isFMSAttached();
  }

  public static Optional<String> getGameData() {
    return DriverStationBackend.getGameData();
  }

  public static String getEventName() {
    return DriverStationBackend.getEventName();
  }

  public static MatchType getMatchType() {
    return DriverStationBackend.getMatchType();
  }

  public static int getMatchNumber() {
    return DriverStationBackend.getMatchNumber();
  }

  public static int getReplayNumber() {
    return DriverStationBackend.getReplayNumber();
  }

  public static Optional<Alliance> getAlliance() {
    return DriverStationBackend.getAlliance();
  }

  public static OptionalInt getLocation() {
    return DriverStationBackend.getLocation();
  }

  // OpMode Wrapping
  public static long addOpMode(
      RobotMode mode,
      String name,
      String group,
      String description,
      Color textColor,
      Color backgroundColor) {
    return org.wpilib.driverstation.RobotState.addOpMode(mode, name, group, description, textColor, backgroundColor);
  }

  public static long removeOpMode(RobotMode mode, String name) {
    return org.wpilib.driverstation.RobotState.removeOpMode(mode, name);
  }

  public static void publishOpModes() {
    org.wpilib.driverstation.RobotState.publishOpModes();
  }

  public static void clearOpModes() {
    org.wpilib.driverstation.RobotState.clearOpModes();
  }

  public static long getOpModeId() {
    return org.wpilib.driverstation.RobotState.getOpModeId();
  }

  public static String getOpMode() {
    return org.wpilib.driverstation.RobotState.getOpMode();
  }

  public static boolean isOpMode(long id) {
    return org.wpilib.driverstation.RobotState.isOpMode(id);
  }

  public static boolean isOpMode(String mode) {
    return org.wpilib.driverstation.RobotState.isOpMode(mode);
  }

}
