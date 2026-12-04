package frc.robot.subsystems.drive;

import static frc.robot.subsystems.drive.FuelRecoveryConstants.*;

import frc.lib.BLine.FollowPath;
import frc.robot.game_util.FieldConstants;
import frc.robot.subsystems.drive.DriveIO.DriveIOInputs;
import java.awt.geom.Rectangle2D;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** Live downhill correction, inspired by Team 581, with bounded ownership of the path. */
public final class FuelRideUpRecovery implements FollowPath.MotionOverride {
  public enum State {
    ARMED,
    REVERSING,
    WAITING_FOR_LEVEL // Only inhibits another correction; the original path keeps running.
  }

  private final Supplier<DriveIOInputs> inputsSupplier;
  private final BooleanSupplier enabled;
  private final DoubleSupplier clock;
  private State state = State.ARMED;
  private double lastTime = Double.NaN;
  private double levelSince = Double.NaN;
  private double recoverySince;
  private double commandedRetreat;
  private double tiltRadians;
  private Translation2d escapeDirection = new Translation2d();
  private boolean onBump;
  private int recoveryCount;
  private String lastExit = "None";

  public FuelRideUpRecovery(
      Supplier<DriveIOInputs> inputsSupplier, BooleanSupplier enabled, DoubleSupplier clock) {
    this.inputsSupplier = inputsSupplier;
    this.enabled = enabled;
    this.clock = clock;
  }

  @Override
  public void reset() {
    // Path handoffs need no new arming dwell. Cancelling an active correction must not
    // let the next path repeatedly renew the budget for the same persistent tilt.
    if (state == State.REVERSING) release("PathEnded");
    lastTime = Double.NaN;
    levelSince = Double.NaN;
    escapeDirection = new Translation2d();
  }

  @Override
  public Optional<ChassisVelocities> update(Pose2d pose, ChassisVelocities previousPathCommand) {
    double now = clock.getAsDouble();
    double dt = Double.isNaN(lastTime) ? 0.02 : now - lastTime;
    lastTime = now;
    DriveIOInputs inputs = inputsSupplier.get();
    double pitch = inputs.gyroPitch - PITCH_OFFSET_RADIANS;
    double roll = inputs.gyroRoll - ROLL_OFFSET_RADIANS;
    tiltRadians = Math.hypot(pitch, roll);
    onBump = isOnBump(pose);

    if (!enabled.getAsBoolean()) {
      reset();
      state = State.ARMED;
      lastExit = "Disabled";
      return Optional.empty();
    }
    if (!inputs.tiltValid
        || !Double.isFinite(tiltRadians)
        || !finite(pose)
        || !finite(previousPathCommand)
        || !Double.isFinite(now)
        || !(dt > 0 && dt <= MAX_SAMPLE_AGE_SECONDS)) {
      return release("InvalidInput");
    }
    // Use only the follower's pose. No midfield rectangle, wall margin, second pose,
    // projected stopping position, or full-distance clearance prerequisite.
    if (onBump) {
      if (tiltRadians >= TRIGGER_TILT_RADIANS || state == State.REVERSING) return release("OnBump");
      levelSince = Double.NaN;
      return Optional.empty();
    }

    boolean level = tiltRadians <= LEVEL_TILT_RADIANS;
    levelSince = level ? (Double.isNaN(levelSince) ? now : levelSince) : Double.NaN;
    if (state == State.WAITING_FOR_LEVEL) {
      if (now - levelSince + 1e-9 >= RECOVERED_LEVEL_SECONDS) state = State.ARMED;
      return Optional.empty();
    }
    if (state == State.REVERSING) {
      // Requested travel bounds the maneuver even with frozen odometry or spinning wheels.
      // It is not a measurement of ground travel or evidence of restored traction.
      commandedRetreat += escapeDirection.getNorm() * REVERSE_SPEED_MPS * dt;
      if (commandedRetreat >= MAX_REVERSE_TRAVEL_METERS) return release("RetreatLimit");
      if (now - recoverySince >= MAX_RECOVERY_SECONDS) return release("Timeout");
      if (level) {
        escapeDirection = new Translation2d();
        if (now - levelSince + 1e-9 >= RECOVERED_LEVEL_SECONDS) {
          state = State.ARMED;
          lastExit = "LevelRecovered";
          return Optional.empty();
        }
        return Optional.of(new ChassisVelocities());
      }
    } else {
      if (tiltRadians < TRIGGER_TILT_RADIANS
          || Math.hypot(previousPathCommand.vx, previousPathCommand.vy) < MIN_PATH_SPEED_MPS)
        return Optional.empty();
      state = State.REVERSING;
      recoverySince = now;
      commandedRetreat = 0;
      levelSince = Double.NaN;
      recoveryCount++;
    }

    // Team-confirmed IMU signs. Like 581's moving recovery point, recompute downhill
    // every cycle rather than continuing toward a fixed retreat endpoint.
    var downhill =
        new Translation2d(-FRONT_UP_PITCH_SIGN * pitch, -LEFT_UP_ROLL_SIGN * roll).div(tiltRadians);
    escapeDirection = downhill.rotateBy(pose.getRotation());
    return Optional.of(
        new ChassisVelocities(
            downhill.getX() * REVERSE_SPEED_MPS, downhill.getY() * REVERSE_SPEED_MPS, 0));
  }

  private Optional<ChassisVelocities> release(String reason) {
    state = State.WAITING_FOR_LEVEL;
    levelSince = Double.NaN;
    escapeDirection = new Translation2d();
    lastExit = reason;
    return Optional.empty();
  }

  /** Robot footprint overlap with the four actual bumps, including front-wheel entry. */
  static boolean isOnBump(Pose2d pose) {
    return overlapsBump(pose, FieldConstants.Bumps.bumpBlueLeft.getBounds2D())
        || overlapsBump(pose, FieldConstants.Bumps.bumpBlueRight.getBounds2D())
        || overlapsBump(pose, FieldConstants.Bumps.bumpRedLeft.getBounds2D())
        || overlapsBump(pose, FieldConstants.Bumps.bumpRedRight.getBounds2D());
  }

  private static boolean overlapsBump(Pose2d pose, Rectangle2D bump) {
    // Circumscribed bumper circle covers all headings without extending an entire field band.
    double dx = pose.getX() - Math.max(bump.getMinX(), Math.min(pose.getX(), bump.getMaxX()));
    double dy = pose.getY() - Math.max(bump.getMinY(), Math.min(pose.getY(), bump.getMaxY()));
    return Math.hypot(dx, dy) <= ROBOT_RADIUS_METERS;
  }

  private static boolean finite(Pose2d pose) {
    return Double.isFinite(pose.getX())
        && Double.isFinite(pose.getY())
        && Double.isFinite(pose.getRotation().getRadians());
  }

  private static boolean finite(ChassisVelocities velocity) {
    return Double.isFinite(velocity.vx)
        && Double.isFinite(velocity.vy)
        && Double.isFinite(velocity.omega);
  }

  public State getState() {
    return state;
  }

  public double getTiltRadians() {
    return tiltRadians;
  }

  public double getCommandedRetreatMeters() {
    return commandedRetreat;
  }

  public Translation2d getEscapeDirection() {
    return escapeDirection;
  }

  public boolean isOnBump() {
    return onBump;
  }

  public int getRecoveryCount() {
    return recoveryCount;
  }

  public String getLastExit() {
    return lastExit;
  }
}
