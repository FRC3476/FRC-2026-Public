package frc.robot.subsystems.shooter;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.util.MagicVirtualSubsystem;
import frc.lib.util.MathHelpers;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.RobotState;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class ShooterManager extends MagicVirtualSubsystem {

    private Shooter shooter;
    private Hood hood;
    private RobotState state;
    private ShooterOverride override = ShooterOverride.NONE;

    public enum ShooterOverride {
        NONE,
        HUB,
        TOWER,
        TRENCH,
        PIT,
        CORNER,
        PASSING,
        TUNING
    }

    public static final ShootingValues TRENCH_SHOOTING_VALUES = ShootingValues.calculateBasedonDistance(3.470);
    public static final ShootingValues CORNER_SHOOTING_VALUES = ShootingValues.calculateBasedonDistance(5.181);
    public static final ShootingValues HUB_SHOOTING_VALUES = ShootingValues.calculateBasedonDistance(1.443);
    public static final ShootingValues TOWER_SHOOTING_VALUES = ShootingValues.calculateBasedonDistance(3.612);
    public static final ShootingValues PIT_SHOOTING_VALUES =
            new ShootingValues(Units.rotationsPerMinuteToRadiansPerSecond(1100), 0.97);
    private Translation2d shooterPose = Translation2d.kZero;
    private Translation2d shooterVelocity = Translation2d.kZero;
    private Translation2d[] shooterState = new Translation2d[2];
    private ShootingValues cachedOTMValues = new ShootingValues(0, 0, false);
    private ShootingValues cachedPassingValue = new ShootingValues(0, 0, false);

    public ShooterManager(RobotContainer container, RobotState robotState) {
        shooter = container.getShooter();
        hood = container.getHood();
        state = robotState;
        // Mark manager as disabled if both subsystems are disabled
        if (shooter.isDisabled() && hood.isDisabled()) {
            setDisabled(true);
        }
    }

    @Override
    public void periodic() {
        if (Constants.fullLogging) Logger.recordOutput("ShooterManager/isShooting", shooter.getIsShooting());

        // Read gyro/odometry-fused field-relative speeds (wheel-odom vx/vy, Pigeon2
        // yaw rate). Using measured (not PID-commanded) omega breaks the positive
        // feedback loop: commanded ω → ω×r tip velocity → virtual-hub tangential
        // offset → desired-heading setpoint shift → wrapped PID error → sign-flipped
        // commanded ω. Robot inertia low-pass-filters measured ω, so the virtual hub
        // can't snap faster than the chassis can physically rotate.
        ChassisSpeeds sotmSpeeds = state.getLatestFusedFieldRelativeChassisSpeed();

        // Project pose forward by phase delay to compensate for sensor/computation latency
        ChassisSpeeds robotRelSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
                sotmSpeeds, RobotState.getGlobalPose().getRotation());
        Pose2d projectedPose = RobotState.getGlobalPose()
                .exp(new Twist2d(
                        robotRelSpeeds.vxMetersPerSecond * ShooterConstants.phaseDelaySeconds,
                        robotRelSpeeds.vyMetersPerSecond * ShooterConstants.phaseDelaySeconds,
                        robotRelSpeeds.omegaRadiansPerSecond * ShooterConstants.phaseDelaySeconds));

        shooterPose = projectedPose
                .getTranslation()
                .plus(ShooterConstants.robotToShooterMeters.rotateBy(projectedPose.getRotation()));
        // Shooter velocity with cross product using measured omega.
        // Using gyro-measured omega (not PID-commanded) breaks the feedback loop:
        // robot inertia acts as a natural low-pass filter on actual rotation rate.
        shooterVelocity = new Translation2d(sotmSpeeds.vxMetersPerSecond, sotmSpeeds.vyMetersPerSecond)
                .plus(MathHelpers.crossProductWithRotation(
                                ShooterConstants.robotToShooterMeters, sotmSpeeds.omegaRadiansPerSecond)
                        .rotateBy(projectedPose.getRotation()));
        shooterState[0] = shooterPose;
        shooterState[1] = shooterPose.plus(shooterVelocity);
        if (Constants.fullLogging) Logger.recordOutput("ShooterManager/shooterPose", shooterPose);
        if (Constants.fullLogging) Logger.recordOutput("ShooterManager/shooterVelocity", shooterVelocity);
        if (Constants.fullLogging) Logger.recordOutput("ShooterManager/shooterState", shooterState);

        // Keep virtual hub always up-to-date so SOTM hub rotation targets the real hub
        // even before startShooting() runs. When velocity is zero, virtual hub == actual hub.
        cachedOTMValues = ShootingValues.calculateOTMShootingParameters(shooterPose, shooterVelocity);
        cachedPassingValue = ShootingValues.calculatePassingValues(shooterPose, RobotState.getPassingTarget());
    }

    @Override
    public void simulationPeriodic() {}

    private void setHoodAngle(DoubleSupplier angleRadians) {
        hood.setHoodAngle(angleRadians.getAsDouble());
    }

    private void setFlywheelVelocity(DoubleSupplier velocityRadiansPerSec) {
        shooter.setShooterCurrentFOCVelocity(velocityRadiansPerSec, override);
    }

    private ShootingValues getShootingValues() {
        switch (override) {
            case HUB:
                return HUB_SHOOTING_VALUES;
            case TOWER:
                return TOWER_SHOOTING_VALUES;
            case CORNER:
                return CORNER_SHOOTING_VALUES;
            case TRENCH:
                return TRENCH_SHOOTING_VALUES;
            case PIT:
                return PIT_SHOOTING_VALUES;
            case PASSING:
                return cachedPassingValue;
            case TUNING:
                return new ShootingValues(0, 0, false);
            case NONE:
            default:
                return cachedOTMValues;
        }
    }

    public Command startShooting() {
        // Whatever is calling startShooting should check if the robot is in the scoring zone.
        return Commands.run(
                        () -> {
                            ShootingValues values = getShootingValues();
                            if (override == ShooterOverride.PASSING) {
                                shooter.setIsPassing(true);
                            } else {
                                shooter.setIsPassing(false);
                            }
                            setFlywheelVelocity(() -> values.getFlywheelRadPS());
                            setHoodAngle(() -> values.getHoodRad());
                            if (Constants.fullLogging)
                                Logger.recordOutput("ShooterManager/isPassing", shooter.getIsPassing());
                            if (Constants.fullLogging)
                                Logger.recordOutput("ShooterManager/canShoot", values.getCanShoot());
                            if (Constants.fullLogging)
                                Logger.recordOutput(
                                        "ShooterManager/FlywheelRadiansPerSecond", values.getFlywheelRadPS());
                            if (Constants.fullLogging)
                                Logger.recordOutput(
                                        "ShooterManager/FlywheelRPM",
                                        Units.radiansPerSecondToRotationsPerMinute(values.getFlywheelRadPS()));
                            if (Constants.fullLogging)
                                Logger.recordOutput("ShooterManager/HoodRadians", values.getHoodRad());
                        },
                        hood,
                        shooter)
                .alongWith(Commands.runOnce(() -> shooter.setShooting(true)));
    }

    public Command revShooter() {
        return shooter.shooterREV();
    }

    public Command stopShooting() {
        return Commands.runOnce(() -> setShooting(false));
    }

    public Command endShootingCycle() {
        if (RobotBase.isReal()) {
            return hood.zeroHoodCommand();
        }
        return Commands.none();
    }

    public void setShooting(boolean shooting) {
        shooter.setShooting(shooting);
    }

    public void setShooterOverride(ShooterOverride override) {
        this.override = override;
    }

    @AutoLogOutput
    public ShooterOverride getShooterOverride() {
        return override;
    }

    public boolean isShooting() {
        return shooter.getIsShooting();
    }

    public record MovingShooterParameters(
            double timeOfFlight_SEC, double flywheelRadPS, double hoodAngleRad, Pose2d robotFuturePose2d) {}
}
