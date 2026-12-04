package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.MetersPerSecond;

import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ApplyRobotSpeeds;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.BLine.FlippingUtil;
import frc.lib.BLine.FollowPath;
import frc.lib.BLine.Path;
import frc.lib.util.BatteryLogger;
import frc.lib.util.LoggedTunableNumber;
import frc.lib.util.LoopTimingLogger;
import frc.lib.util.MathHelpers;
import frc.lib.util.RobotTime;
import frc.lib.util.Util;
import frc.lib.util.simulation.MapleSimSwerveDrivetrain;
import frc.robot.RobotContainer;
import frc.robot.RobotState;
import frc.robot.game_util.FieldConstants;
import frc.robot.game_util.FieldUtils;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.DriveConstants.ClimbSide;
import frc.robot.subsystems.drive.IO.DriveIOSim;
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.subsystems.shooter.ShootingValues;
import frc.robot.subsystems.vision.VisionFieldPoseEstimate;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/**
 * The {@code DriveSubsystem} controls the robot's swerve drive base. It handles all driving
 * operations, including manual control, autonomous path following, and integration with sensors and
 * vision systems.
 */
public class Drive extends SubsystemBase {
    DriveIO io;

    DriveIOInputsAutoLogged inputs = new DriveIOInputsAutoLogged();

    RobotState robotState;

    private FollowPath.Builder pathBuilder;

    // Rotation override state for blending hub rotation into BLine path following
    private FollowPath activeFollowPathCommand = null;
    private Supplier<Double> rotationOverrideSupplier = null;
    private double rotationOverrideDistanceThreshold = 0.0;

    // SOTM override state for BLine path following with shoot-on-the-move constraints
    private boolean sotmOverrideActive = false;
    private double sotmOverrideDistanceThreshold = 0.0;
    private double sotmFilteredOmega = 0.0;

    DriveViz telemetry = new DriveViz(DriveConstants.kDriveMaxSpeed);

    SlewRateLimiter xRateLimiter = new SlewRateLimiter(DriveConstants.kSOTMSlewRate);
    SlewRateLimiter yRateLimiter = new SlewRateLimiter(DriveConstants.kSOTMSlewRate);

    // tunables:
    private LoggedTunableNumber autoRotationAlpha =
            new LoggedTunableNumber(getName() + "/autoRotationAlpha", ShooterConstants.omegaFilterAlpha);

    // Controller controller;
    private final ApplyRobotSpeeds stopRequest =
            new ApplyRobotSpeeds().withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    private boolean rotateTowardsMovement = false;
    private ClimbSide climbSide = ClimbSide.NONE;
    private boolean rotateHeading = false;

    public Drive(RobotState robotState, DriveIO io) {
        this.robotState = robotState;
        this.io = io;

        pathBuilder = new FollowPath.Builder(
                        this, // The drive subsystem to require
                        () -> RobotState.getGlobalPose(), // Supplier for current robot pose
                        () -> robotState.getLatestFusedRobotRelativeChassisSpeed(), // Supplier for current speeds
                        (request) -> {
                            ChassisSpeeds finalSpeeds =
                                    sotmOverrideActive ? applySOTMOverride(request) : applyRotationOverride(request);
                            this.setControl(new SwerveRequest.ApplyRobotSpeeds()
                                    .withSpeeds(finalSpeeds)
                                    .withDesaturateWheelSpeeds(true));
                        }, // Consumer to drive the robot
                        DriveConstants.translationalPID, // Translation PID
                        DriveConstants.rotationalPID, // Rotation PID
                        DriveConstants.crossTrackPID // Cross-track PID
                        )
                .withDefaultShouldFlip();

        FollowPath.setDoubleLoggingConsumer(pair -> {
            Logger.recordOutput(
                    pair.getFirst(),
                    pair.getSecond()); // not logged under drive since bline logs other values in own folder, want
            // to keep bline values together
        });

        FollowPath.setBooleanLoggingConsumer(pair -> {
            Logger.recordOutput(pair.getFirst(), pair.getSecond());
        });

        FollowPath.setPoseLoggingConsumer(pair -> {
            Logger.recordOutput(pair.getFirst(), pair.getSecond());
        });

        FollowPath.setTranslationListLoggingConsumer(pair -> {
            Logger.recordOutput(pair.getFirst(), pair.getSecond());
        });

        setDefaultCommand(Commands.idle(this).withName("Do Nothing Drive"));
    }

    private ChassisSpeeds applyRotationOverride(ChassisSpeeds input) {
        if (rotationOverrideSupplier == null || activeFollowPathCommand == null) {
            return input;
        }

        double remainingDistance = activeFollowPathCommand.calculateRemainingPathDistance();
        Logger.recordOutput("Drive/RotOverrideRemainingDist", remainingDistance);

        if (remainingDistance > rotationOverrideDistanceThreshold) {
            Logger.recordOutput("Drive/RotOverrideActive", false);
            return input;
        }

        double targetAngle = rotationOverrideSupplier.get();
        double currentHeading = RobotState.getGlobalPose().getRotation().getRadians();
        double omega = DriveConstants.autoAlignPID.calculate(currentHeading, targetAngle);

        Logger.recordOutput("Drive/RotOverrideActive", true);
        Logger.recordOutput("Drive/RotOverrideOmega", omega);

        return new ChassisSpeeds(input.vxMetersPerSecond, input.vyMetersPerSecond, omega);
    }

    private ChassisSpeeds applySOTMOverride(ChassisSpeeds robotRelativeInput) {
        if (!sotmOverrideActive || activeFollowPathCommand == null) {
            return robotRelativeInput;
        }

        double remainingDistance = activeFollowPathCommand.calculateRemainingPathDistance();
        Logger.recordOutput("Drive/SOTMOverrideRemainingDist", remainingDistance);

        if (remainingDistance > sotmOverrideDistanceThreshold) {
            Logger.recordOutput("Drive/SOTMOverrideActive", false);
            return robotRelativeInput;
        }

        // --- 1. Compute omega targeting virtual hub, with low-pass filter ---
        double currentHeading = RobotState.getGlobalPose().getRotation().getRadians();
        double rawOmega = DriveConstants.autoAlignPID.calculate(
                currentHeading, getDesiredHubFacingAngleRadians(ShootingValues.getVirtualHub()));
        sotmFilteredOmega += autoRotationAlpha.getAsDouble() * (rawOmega - sotmFilteredOmega);
        sotmFilteredOmega = Util.clamp(sotmFilteredOmega, DriveConstants.kDriveMaxAngularRate);

        double vx = robotRelativeInput.vxMetersPerSecond;
        double vy = robotRelativeInput.vyMetersPerSecond;

        // --- 2. Polar velocity limiting ---
        Translation2d hubPosition =
                Util.isRedSide() ? FieldConstants.Hub.redHubCenter2d : FieldConstants.Hub.blueHubCenter2d;
        double distToHub = RobotState.getGlobalPose().getTranslation().getDistance(hubPosition);
        double maxLinearSpeed = ShooterConstants.driveLaunchMaxPolarVelocityRadPerSec * distToHub;
        double commandedSpeed = Math.hypot(vx, vy);
        if (commandedSpeed > maxLinearSpeed && commandedSpeed > 0) {
            double scale = maxLinearSpeed / commandedSpeed;
            vx *= scale;
            vy *= scale;
        }

        ChassisSpeeds polarLimited = new ChassisSpeeds(vx, vy, sotmFilteredOmega);

        // --- 3. COR offset: rotate around shooter when nearly aligned ---
        double angularErrorDeg = Math.toDegrees(Math.abs(getAutoAlignErrorRadian(ShootingValues.getVirtualHub())));
        double corScalar = MathUtil.clamp(
                (angularErrorDeg - ShooterConstants.driveLaunchCORMinErrorDeg)
                        / (ShooterConstants.driveLaunchCORMaxErrorDeg - ShooterConstants.driveLaunchCORMinErrorDeg),
                0.0,
                1.0);
        Translation2d shooterToRobot = ShooterConstants.robotToShooterMeters.unaryMinus();
        // Rotation2d.kZero because both offset and speeds are robot-relative
        ChassisSpeeds adjusted =
                MathHelpers.transformVelocity(polarLimited, shooterToRobot.times(1.0 - corScalar), Rotation2d.kZero);

        // --- 4. Store SOTM velocity (field-relative) for ShooterManager ---
        Rotation2d heading = RobotState.getGlobalPose().getRotation();
        ChassisSpeeds fieldRelative = new ChassisSpeeds(
                adjusted.vxMetersPerSecond * heading.getCos() - adjusted.vyMetersPerSecond * heading.getSin(),
                adjusted.vxMetersPerSecond * heading.getSin() + adjusted.vyMetersPerSecond * heading.getCos(),
                adjusted.omegaRadiansPerSecond);
        robotState.setSotmSetpointVelocity(fieldRelative);

        // --- 5. Log diagnostics ---
        Logger.recordOutput("Drive/SOTMOverrideActive", true);
        Logger.recordOutput("Drive/sotmFilteredOmega", sotmFilteredOmega);
        Logger.recordOutput("Drive/sotmCorScalar", corScalar);
        Logger.recordOutput("Drive/sotmPolarVelocityLimit", maxLinearSpeed);

        return adjusted;
    }

    private ChassisSpeeds applyDeadband(ChassisSpeeds input) {
        if (Math.hypot(input.vxMetersPerSecond, input.vyMetersPerSecond) < 0.05) {
            input.vxMetersPerSecond = input.vyMetersPerSecond = 0.0;
        }
        if (Math.abs(input.omegaRadiansPerSecond) < 0.05) {
            input.omegaRadiansPerSecond = 0.0;
        }
        return input;
    }

    @AutoLogOutput(key = "Drive/isRollStable")
    public boolean isRollStable() {
        return Math.abs(inputs.gyroRoll) < DriveConstants.SCORING_MAX_ROLL_RADIANS
                && Math.abs(inputs.gyroRollVelocity) < DriveConstants.SCORING_MAX_ROLL_VELOCITY_RADPERSEC;
    }

    @AutoLogOutput(key = "Drive/isPitchStable")
    public boolean isPitchStable() {
        return Math.abs(inputs.gyroPitch) < DriveConstants.SCORING_MAX_PITCH_RADIANS
                && Math.abs(inputs.gyroPitchVelocity) < DriveConstants.SCORING_MAX_PITCH_VELOCITY_RADPERSEC;
    }

    @AutoLogOutput(key = "Drive/isRobotStable")
    public boolean isRobotStable() {
        return isPitchStable()
                && isRollStable()
                && Units.MetersPerSecond.of(
                                Math.hypot(inputs.Speeds.vxMetersPerSecond, inputs.Speeds.vyMetersPerSecond))
                        .lte(DriveConstants.SCORING_MAX_LINEAR_VELOCITY)
                && Units.RadiansPerSecond.of(Math.abs(inputs.Speeds.omegaRadiansPerSecond))
                        .lte(DriveConstants.SCORING_MAX_ANGULAR_VELOCITY);
    }

    public double getGoalRelativeTangentialSpeed() {
        Translation2d robotVelocity =
                new Translation2d(inputs.Speeds.vxMetersPerSecond, inputs.Speeds.vyMetersPerSecond);
        Translation2d tangentialUnitVector = new Translation2d(
                1, new Rotation2d(getAutoAlignErrorRadian() - edu.wpi.first.math.util.Units.degreesToRadians(90)));
        Translation2d tangentialRobotVector = MathHelpers.projectOnto(robotVelocity, tangentialUnitVector);

        return tangentialRobotVector.getNorm();
    }

    public double getGoalRelativeRadialSpeed() {
        Translation2d robotVelocity =
                new Translation2d(inputs.Speeds.vxMetersPerSecond, inputs.Speeds.vyMetersPerSecond);
        Translation2d radialUnitVector = new Translation2d(1, new Rotation2d(getAutoAlignErrorRadian()));
        Translation2d radialRobotVector = MathHelpers.projectOnto(robotVelocity, radialUnitVector);

        return radialRobotVector.getNorm();
    }

    @Override
    public void periodic() {
        double timestamp = RobotTime.getTimestampSeconds();

        LoopTimingLogger.startTiming("Drive/readInputs");
        io.readInputs(inputs);
        io.updateOperatorPerspective();
        LoopTimingLogger.endTiming("Drive/readInputs");
        LoopTimingLogger.startTiming("Drive/telemeterize");
        telemetry.telemeterize(inputs);
        LoopTimingLogger.endTiming("Drive/telemeterize");
        Logger.processInputs("DriveInputs", inputs);
        io.logModules(inputs);

        // Report drive motor currents for power logging
        BatteryLogger.reportCurrentUsage("Drive/FL-Drive", inputs.flDriveCurrentAmps);
        BatteryLogger.reportCurrentUsage("Drive/FL-Steer", inputs.flSteerCurrentAmps);
        BatteryLogger.reportCurrentUsage("Drive/FR-Drive", inputs.frDriveCurrentAmps);
        BatteryLogger.reportCurrentUsage("Drive/FR-Steer", inputs.frSteerCurrentAmps);
        BatteryLogger.reportCurrentUsage("Drive/BL-Drive", inputs.blDriveCurrentAmps);
        BatteryLogger.reportCurrentUsage("Drive/BL-Steer", inputs.blSteerCurrentAmps);
        BatteryLogger.reportCurrentUsage("Drive/BR-Drive", inputs.brDriveCurrentAmps);
        BatteryLogger.reportCurrentUsage("Drive/BR-Steer", inputs.brSteerCurrentAmps);
        Logger.recordOutput("Drive/PredictedPose_3sec", robotState.getPredictedFieldToRobot(3.0));
        Logger.recordOutput("Drive/isOnBumps", RobotState.isOnBumps());
        Logger.recordOutput("Drive/isInTrench", RobotState.isInTrench());
        Logger.recordOutput("Drive/isInScore", RobotState.isInScoringZone());
        Logger.recordOutput("Drive/isInDepot", RobotState.isInDepot());
        Logger.recordOutput("Drive/ErrortoHubRad", getAutoAlignErrorRadian());
        Logger.recordOutput("Drive/rotateToggler", rotateHeading);
        Logger.recordOutput("Drive/DistanceToHub", distanceToHub());
        Logger.recordOutput(
                "Drive/X in Inch",
                edu.wpi.first.math.util.Units.metersToInches(
                        RobotState.getGlobalPose().getX()));
        Logger.recordOutput(
                "Drive/Y in Inch",
                edu.wpi.first.math.util.Units.metersToInches(
                        RobotState.getGlobalPose().getY()));
        Logger.recordOutput("Drive/GlobalPose", RobotState.getGlobalPose());
        Logger.recordOutput("Drive/ClimbSide", climbSide);
        // Send robot orientation to Limelights for MegaTag2
        if (DriverStation.isDisabled()) {
            configureStandardDevsForDisabled();
        } else {
            configureStandardDevsForEnabled();
        }
        if (RobotState.isOnBumps()) {
            io.setStateStdDevs(DriveConstants.RAMP_STD_DEVS); // needs empirical testing
        }
        Translation3d unstableVector =
                new Translation3d(0, 0, 1).rotateBy(new Rotation3d(inputs.gyroRoll, inputs.gyroPitch, 0));
        if (MathHelpers.angleBetween(new Translation3d(0, 0, 1), unstableVector)
                > DriveConstants.UNSTABLE_WHEELS_THRESHOLD_RADIANS) {
            io.setStateStdDevs(DriveConstants.UNSTABLE_STD_DEVS);
        }
        Logger.recordOutput("Drive/unstableVector", unstableVector);
        Logger.recordOutput("Drive/latencyPeriodicSec", RobotTime.getTimestampSeconds() - timestamp);
        Logger.recordOutput(
                "Drive/currentCommand",
                (getCurrentCommand() == null) ? "Default" : getCurrentCommand().getName());
    }

    public void resetOdometry(Pose2d pose) {
        io.resetOdometry(pose);
    }

    public void setControl(SwerveRequest request) {
        io.setControl(request);
    }

    // API
    public Command applyRequest(Supplier<SwerveRequest> requestSupplier) {
        return io.applyRequest(requestSupplier, this).withName("Swerve drive request");
    }

    public void addVisionMeasurement(VisionFieldPoseEstimate visionFieldPoseEstimate) {
        io.addVisionMeasurement(visionFieldPoseEstimate);
    }

    public void setStateStdDevs(double xStd, double yStd, double rotStd) {
        io.setStateStdDevs(xStd, yStd, rotStd);
    }

    /** Returns the maximum linear speed in meters per sec. */
    public double getMaxLinearSpeedMetersPerSec() {
        return TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    }

    /** Returns the maximum angular speed in radians per sec. */
    public double getMaxAngularSpeedRadPerSec() {
        return getMaxLinearSpeedMetersPerSec() / DriveConstants.DRIVE_BASE_RADIUS;
    }

    public void toggleRotateHeading() {
        rotateHeading = !rotateHeading;
    }

    public boolean getRotateHeading() {
        return rotateHeading;
    }

    public MapleSimSwerveDrivetrain getMapleSimDrive() {
        if (io instanceof DriveIOSim) {
            return ((DriveIOSim) io).getDriveSimulation();
        }
        return null;
    }

    public void configureStandardDevsForDisabled() {
        setStateStdDevs(
                DriveConstants.kDisabledDriveXStdDev,
                DriveConstants.kDisabledDriveYStdDev,
                DriveConstants.kDisabledDriveRotStdDev);
    }

    public void configureStandardDevsForEnabled() {
        setStateStdDevs(
                DriveConstants.kEnabledDriveXStdDev,
                DriveConstants.kEnabledDriveYStdDev,
                DriveConstants.kEnabledDriveRotStdDev);
    }

    /** Sends robot gyro orientation to Cameras for MegaTag2 pose estimation. */
    private void sendRobotOrientationToCamera() {
        // Convert radians to degrees for Camera API
        double yawDegrees = inputs.Pose.getRotation().getDegrees();

        // TODO: Send to both Cameras

    }

    /** Runs characterization at the specified voltage */
    public void runCharacterization(double volts) {
        io.runCharacterization(volts);
    }

    /** Returns average FF characterization velocity */
    public double getFFCharacterizationVelocity() {
        return io.getFFCharacterizationVelocity();
    }

    /** Returns wheel radius characterization positions */
    public double[] getWheelRadiusCharacterizationPositions() {
        return io.getWheelRadiusCharacterizationPositions();
    }

    /** Returns current rotation */
    public Rotation2d getRotation() {
        return io.getRotation();
    }

    public Command stop() {
        SwerveRequest.FieldCentric fieldCentricReq =
                new SwerveRequest.FieldCentric().withDriveRequestType(SwerveModule.DriveRequestType.Velocity);
        return Commands.runOnce(
                () -> {
                    this.setControl(
                            fieldCentricReq.withVelocityX(0).withVelocityY(0).withRotationalRate(0));
                },
                this);
    }

    public Command joystickDrive(
            DoubleSupplier xSupplier,
            DoubleSupplier ySupplier,
            DoubleSupplier omegaSupplier,
            DoubleSupplier rightYSupplier,
            RobotContainer container) {

        SwerveRequest.FieldCentric fieldCentricReq = new SwerveRequest.FieldCentric()
                // .withDeadband(
                //     Constants.DriveConstants.kDriveMaxSpeed * 0.025) // Add a 5% deadband in open
                // loop
                // .withRotationalDeadband(
                //     Constants.DriveConstants.kDriveMaxAngularRate * Constants.kSteerJoystickDeadband)
                .withDriveRequestType(SwerveModule.DriveRequestType.Velocity);

        return Commands.run(
                        () -> {

                            // Square linear values for more precise control

                            double xJoy = xSupplier.getAsDouble();
                            double yJoy = ySupplier.getAsDouble();
                            xJoy = Util.handleDeadband(xJoy, 0.05);
                            yJoy = Util.handleDeadband(yJoy, 0.05);
                            xJoy = Math.copySign(xJoy * xJoy, xJoy);
                            yJoy = Math.copySign(yJoy * yJoy, yJoy);

                            //   // Apply rotation deadband
                            //   double omega = MathUtil.applyDeadband(omegaSupplier.getAsDouble(), DEADBAND);

                            // Square rotation value for more precise control
                            double omega = omegaSupplier.getAsDouble();
                            omega = Util.handleDeadband(omega, 0.1);
                            omega = Math.copySign(omega * omega, omega);
                            double turnY = rightYSupplier.getAsDouble();
                            Logger.recordOutput("Drive/turnY", turnY);

                            turnY = Util.handleDeadband(turnY, 0.05);
                            turnY = Math.copySign(turnY * turnY, turnY);

                            if (rotateHeading) {
                                double direction = Math.atan2(omega, turnY);
                                if (FieldUtils.isRedAlliance()) direction += Math.PI;
                                Logger.recordOutput("SnakeDirection", direction);
                                if (Math.hypot(omega, turnY) > 0.0) {
                                    omega = DriveConstants.movementDirectionAnglePID.calculate(
                                            getRotateInMovementDirectionErrorRadian(direction), 0);
                                    // / 2;
                                }
                            }
                            // Convert to field relative speeds & send command
                            this.setControl(fieldCentricReq
                                    .withVelocityX(xJoy * DriveConstants.kDriveMaxSpeed)
                                    .withVelocityY(yJoy * DriveConstants.kDriveMaxSpeed)
                                    .withRotationalRate(omega * DriveConstants.kDriveMaxAngularRate));
                        },
                        this)
                .withName("Joystick Drive");
    }

    public Command joystickDriveRobotRelative(
            DoubleSupplier xSupplier, DoubleSupplier ySupplier, DoubleSupplier omegaSupplier) {

        SwerveRequest.RobotCentric robotCentricReq = new SwerveRequest.RobotCentric()
                // .withDeadband(
                //     Constants.DriveConstants.kDriveMaxSpeed * 0.025) // Add a 5% deadband in open
                // loop
                // .withRotationalDeadband(
                //     Constants.DriveConstants.kDriveMaxAngularRate * Constants.kSteerJoystickDeadband)
                .withDriveRequestType(SwerveModule.DriveRequestType.Velocity);

        return Commands.run(
                () -> {
                    // Square linear values for more precise control
                    double xJoy = xSupplier.getAsDouble();
                    double yJoy = ySupplier.getAsDouble();
                    xJoy = Util.handleDeadband(xJoy, 0.05);
                    yJoy = Util.handleDeadband(yJoy, 0.05);
                    xJoy = Math.copySign(xJoy * xJoy, xJoy);
                    yJoy = Math.copySign(yJoy * yJoy, yJoy);

                    //   // Apply rotation deadband
                    //   double omega = MathUtil.applyDeadband(omegaSupplier.getAsDouble(), DEADBAND);

                    // Square rotation value for more precise control
                    double omega = omegaSupplier.getAsDouble();
                    omega = Util.handleDeadband(omega, 0.1);
                    omega = Math.copySign(omega * omega, omega);

                    // Convert to field relative speeds & send command
                    this.setControl(robotCentricReq
                            .withVelocityX(xJoy * DriveConstants.kDriveMaxSpeed)
                            .withVelocityY(yJoy * DriveConstants.kDriveMaxSpeed)
                            .withRotationalRate(omega * DriveConstants.kDriveMaxAngularRate));
                },
                this);
    }

    public Command XStop() {
        SwerveRequest.SwerveDriveBrake Xstop = new SwerveRequest.SwerveDriveBrake();
        return Commands.run(() -> {
            this.setControl(Xstop);
        });
    }

    public Command XStopRequire() {
        Command xstop = XStop();
        xstop.addRequirements(this);
        return xstop;
    }

    public Command autoRotateToHub() {
        class AutoAlignCommand extends Command {
            public AutoAlignCommand() {
                this.addRequirements(Drive.this);
            }

            @Override
            public void execute() {
                double currentHeading = RobotState.getGlobalPose().getRotation().getRadians();
                double omega = DriveConstants.autoAlignPID.calculate(currentHeading, getDesiredHubFacingAngleRadians());
                Logger.recordOutput("Drive/autoAlignOmega", omega);
                ChassisSpeeds speeds = new ChassisSpeeds(0, 0, omega);
                Drive.this.setControl(new SwerveRequest.ApplyRobotSpeeds()
                        .withSpeeds(speeds)
                        .withDriveRequestType(DriveRequestType.Velocity)
                        .withDesaturateWheelSpeeds(true));
            }

            @Override
            public void end(boolean interrupt) {
                DriveConstants.autoAlignPID.reset();
            }

            @Override
            public boolean isFinished() {
                return false;
            }
        }
        return new AutoAlignCommand();
    }

    public Command autoRotateToHubAndXWheel() {
        SwerveRequest.SwerveDriveBrake Xstop = new SwerveRequest.SwerveDriveBrake();

        class AutoAlignCommand extends Command {
            public AutoAlignCommand() {
                this.addRequirements(Drive.this);
            }

            @Override
            public void execute() {
                double currentHeading = RobotState.getGlobalPose().getRotation().getRadians();
                double omega = DriveConstants.autoAlignPID.calculate(currentHeading, getDesiredHubFacingAngleRadians());
                Logger.recordOutput("Drive/autoAlignOmega", omega);
                ChassisSpeeds speeds = new ChassisSpeeds(0, 0, omega);
                if (DriveConstants.autoAlignPID.atSetpoint()) {
                    Drive.this.setControl(Xstop);
                } else {
                    Drive.this.setControl(new SwerveRequest.ApplyRobotSpeeds()
                            .withSpeeds(speeds)
                            .withDriveRequestType(DriveRequestType.Velocity)
                            .withDesaturateWheelSpeeds(true));
                }
            }

            @Override
            public void end(boolean interrupt) {
                DriveConstants.autoAlignPID.reset();
            }

            @Override
            public boolean isFinished() {
                return false;
            }
        }
        return new AutoAlignCommand().withName("AutoAlignThenX");
    }

    public Command moveOnshootToHub(DoubleSupplier xSupplier, DoubleSupplier ySupplier) {
        class AutoAlignWhileMovingCommand extends Command {
            DoubleSupplier x;
            DoubleSupplier y;
            private double filteredOmega = 0.0;

            public AutoAlignWhileMovingCommand(DoubleSupplier x, DoubleSupplier y) {
                this.addRequirements(Drive.this);
                this.x = x;
                this.y = y;
            }

            @Override
            public void initialize() {
                xRateLimiter.reset(0);
                yRateLimiter.reset(0);
                filteredOmega = 0.0;
            }

            @Override
            public void execute() {
                // --- 1. Compute auto-align omega with low-pass filter ---%
                double currentHeading = RobotState.getGlobalPose().getRotation().getRadians();
                double rawOmega = DriveConstants.autoAlignPID.calculate(
                        currentHeading, getDesiredHubFacingAngleRadians(ShootingValues.getVirtualHub()));
                filteredOmega += autoRotationAlpha.getAsDouble() * (rawOmega - filteredOmega);

                filteredOmega = Util.clamp(filteredOmega, DriveConstants.kDriveMaxAngularRate);
                // --- 2. Process joystick input ---
                double xJoy = FieldUtils.isBlueAlliance() ? -x.getAsDouble() : x.getAsDouble();
                double yJoy = FieldUtils.isBlueAlliance() ? -y.getAsDouble() : y.getAsDouble();
                xJoy = Util.handleDeadband(xJoy, 0.05);
                yJoy = Util.handleDeadband(yJoy, 0.05);
                xJoy = Math.copySign(xJoy * xJoy, xJoy);
                yJoy = Math.copySign(yJoy * yJoy, yJoy);
                xJoy = Util.clamp(xJoy, DriveConstants.kSOTMMaxSpeed);
                yJoy = Util.clamp(yJoy, DriveConstants.kSOTMMaxSpeed);
                xJoy = xRateLimiter.calculate(xJoy);
                yJoy = yRateLimiter.calculate(yJoy);

                // --- 3. Polar velocity limiting ---
                Translation2d hubPosition =
                        Util.isRedSide() ? FieldConstants.Hub.redHubCenter2d : FieldConstants.Hub.blueHubCenter2d;
                double distToHub = RobotState.getGlobalPose().getTranslation().getDistance(hubPosition);
                double maxLinearSpeed = ShooterConstants.driveLaunchMaxPolarVelocityRadPerSec * distToHub;
                double commandedSpeed =
                        Math.hypot(xJoy * DriveConstants.kDriveMaxSpeed, yJoy * DriveConstants.kDriveMaxSpeed);
                if (commandedSpeed > maxLinearSpeed && commandedSpeed > 0) {
                    double scale = maxLinearSpeed / commandedSpeed;
                    xJoy *= scale;
                    yJoy *= scale;
                }

                // --- 4. Build field-relative speeds ---
                ChassisSpeeds speeds = new ChassisSpeeds(
                        -xJoy * DriveConstants.kDriveMaxSpeed, -yJoy * DriveConstants.kDriveMaxSpeed, filteredOmega);

                // --- 5. COR offset: rotate around shooter when nearly aligned ---
                double angularErrorDeg =
                        Math.toDegrees(Math.abs(getAutoAlignErrorRadian(ShootingValues.getVirtualHub())));
                double corScalar = MathUtil.clamp(
                        (angularErrorDeg - ShooterConstants.driveLaunchCORMinErrorDeg)
                                / (ShooterConstants.driveLaunchCORMaxErrorDeg
                                        - ShooterConstants.driveLaunchCORMinErrorDeg),
                        0.0,
                        1.0);
                // Transform: compute robot-center velocity for off-center rotation
                // shooterToRobot = -robotToShooter = (0.3, 0)
                Translation2d shooterToRobot = ShooterConstants.robotToShooterMeters.unaryMinus();
                ChassisSpeeds adjustedSpeeds = MathHelpers.transformVelocity(
                        speeds,
                        shooterToRobot.times(1.0 - corScalar),
                        RobotState.getGlobalPose().getRotation());

                // --- 6. Drive with adjusted speeds ---
                Logger.recordOutput("Drive/autoAlignOmega", filteredOmega);
                Logger.recordOutput("Drive/corScalar", corScalar);
                Logger.recordOutput("Drive/polarVelocityLimit", maxLinearSpeed);
                Drive.this.setControl(new SwerveRequest.ApplyFieldSpeeds()
                        .withSpeeds(adjustedSpeeds)
                        .withDriveRequestType(DriveRequestType.Velocity)
                        .withDesaturateWheelSpeeds(true));

                // --- 7. Store COR-adjusted velocity for ShooterManager (one-frame delay) ---
                robotState.setSotmSetpointVelocity(adjustedSpeeds);
            }

            @Override
            public void end(boolean interrupt) {
                DriveConstants.autoAlignPID.reset();
            }

            @Override
            public boolean isFinished() {
                return false;
            }
        }
        return new AutoAlignWhileMovingCommand(xSupplier, ySupplier);
    }

    public Command moveOnshootToDS(DoubleSupplier xSupplier, DoubleSupplier ySupplier) {
        class AutoAlignWhileMovingCommand extends Command {
            DoubleSupplier x;
            DoubleSupplier y;
            private double filteredOmega = 0.0;

            public AutoAlignWhileMovingCommand(DoubleSupplier x, DoubleSupplier y) {
                this.addRequirements(Drive.this);
                this.x = x;
                this.y = y;
            }

            @Override
            public void initialize() {
                xRateLimiter.reset(0);
                yRateLimiter.reset(0);
                filteredOmega = 0.0;
            }

            @Override
            public void execute() {
                // --- 1. Compute auto-align omega with low-pass filter ---%
                double rawOmega = DriveConstants.autoAlignPID.calculate(
                        getAutoAlignErrorRadian(RobotState.getPassingTarget()), 0);
                Logger.recordOutput("Drive/ShootTarget", RobotState.getPassingTarget());
                filteredOmega += autoRotationAlpha.getAsDouble() * (rawOmega - filteredOmega);

                // --- 2. Process joystick input ---
                filteredOmega = Util.clamp(filteredOmega, DriveConstants.kDriveMaxAngularRate);
                // --- 2. Process joystick input ---
                double xJoy = FieldUtils.isBlueAlliance() ? -x.getAsDouble() : x.getAsDouble();
                double yJoy = FieldUtils.isBlueAlliance() ? -y.getAsDouble() : y.getAsDouble();
                xJoy = Util.handleDeadband(xJoy, 0.05);
                yJoy = Util.handleDeadband(yJoy, 0.05);
                xJoy = Math.copySign(xJoy * xJoy, xJoy);
                yJoy = Math.copySign(yJoy * yJoy, yJoy);
                xJoy = Util.clamp(
                        xJoy, DriveConstants.kSOTMMaxSpeed + 0.3); // no limit on the y-axis since it's not a concern
                xJoy = xRateLimiter.calculate(xJoy);

                // --- 4. Build field-relative speeds ---
                ChassisSpeeds speeds = new ChassisSpeeds(
                        -xJoy * DriveConstants.kDriveMaxSpeed, -yJoy * DriveConstants.kDriveMaxSpeed, filteredOmega);

                // --- 6. Drive with adjusted speeds ---
                Logger.recordOutput("Drive/autoAlignOmega", filteredOmega);
                Drive.this.setControl(new SwerveRequest.ApplyFieldSpeeds()
                        .withSpeeds(speeds)
                        .withDriveRequestType(DriveRequestType.Velocity)
                        .withDesaturateWheelSpeeds(true));
            }

            @Override
            public void end(boolean interrupt) {
                DriveConstants.autoAlignPID.reset();
            }

            @Override
            public boolean isFinished() {
                return false;
            }
        }
        return new AutoAlignWhileMovingCommand(xSupplier, ySupplier);
    }

    @AutoLogOutput(key = "Drive/isAtAutoAlignSetpoint")
    public boolean isAutoAlignAtSetpoint() {
        return DriveConstants.autoAlignPID.atSetpoint();
    }

    private double getAutoAlignErrorRadian() { // CCW positive
        Translation2d hubPose =
                Util.isRedSide() ? FieldConstants.Hub.redHubCenter2d : FieldConstants.Hub.blueHubCenter2d;
        return getAutoAlignErrorRadian(hubPose);
    }

    private double getAutoAlignErrorRadian(Translation2d hubPose) { // CCW positive
        Pose2d currentPose = RobotState.getGlobalPose();
        double angleToHub = Math.atan2(hubPose.getY() - currentPose.getY(), hubPose.getX() - currentPose.getX());
        double angleError = MathUtil.angleModulus(currentPose.getRotation().getRadians() - angleToHub + Math.PI);
        return angleError;
    }

    private double getDesiredHubFacingAngleRadians() {
        Translation2d hubPose =
                Util.isRedSide() ? FieldConstants.Hub.redHubCenter2d : FieldConstants.Hub.blueHubCenter2d;
        return getDesiredHubFacingAngleRadians(hubPose);
    }

    // Rear-firing: desired robot heading points FROM hub TO robot, so the back of the
    // robot points at the hub. Returned as a continuous angle (no wrapping) so the heading
    // PID's enableContinuousInput can correctly close the loop across ±π.
    private double getDesiredHubFacingAngleRadians(Translation2d hubPose) {
        Pose2d currentPose = RobotState.getGlobalPose();
        return Math.atan2(currentPose.getY() - hubPose.getY(), currentPose.getX() - hubPose.getX());
    }

    private double getRotateInMovementDirectionErrorRadian(double target) { // CCW positive
        Pose2d currentPose = RobotState.getGlobalPose();
        double angleError = MathUtil.angleModulus(currentPose.getRotation().getRadians() - target);
        return angleError;
    }

    public Command joystickDriveOverBump(
            DoubleSupplier xSupplier, DoubleSupplier ySupplier, DoubleSupplier omegaSupplier) {

        SwerveRequest.FieldCentric fieldCentricReq = new SwerveRequest.FieldCentric()
                // .withDeadband(
                //     Constants.DriveConstants.kDriveMaxSpeed * 0.025) // Add a 5% deadband in open
                // loop
                // .withRotationalDeadband(
                //     Constants.DriveConstants.kDriveMaxAngularRate * Constants.kSteerJoystickDeadband)
                .withDriveRequestType(SwerveModule.DriveRequestType.Velocity);

        return Commands.run(
                () -> {
                    // Square linear values for more precise control
                    double xJoy = xSupplier.getAsDouble();
                    double yJoy = ySupplier.getAsDouble();
                    xJoy = Util.handleDeadband(xJoy, 0.05);
                    yJoy = Util.handleDeadband(yJoy, 0.05);
                    xJoy = Math.copySign(xJoy * xJoy, xJoy);
                    yJoy = Math.copySign(yJoy * yJoy, yJoy);

                    //   // Apply rotation deadband
                    //   double omega = MathUtil.applyDeadband(omegaSupplier.getAsDouble(), DEADBAND);

                    // Square rotation value for more precise control
                    double omega = omegaSupplier.getAsDouble();
                    omega = Util.handleDeadband(omega, 0.1);
                    omega = Util.clamp(omega, -0.9999, 0.9999);

                    // now you figure out which direction you should nudge the robot (compare the robot's
                    // current heading to the target angle you found above)
                    int[] goals = {30, 60, 120, 150, 210, 240, 300, 330};

                    double degree =
                            (Double) RobotState.getGlobalPose().getRotation().getDegrees() + 180;
                    int factor = (int) degree / 45 % 8;
                    int targetGoal = goals[factor];
                    Logger.recordOutput("Drive/TargetGoalBump", targetGoal);

                    if (!Util.epsilonEquals(targetGoal, degree, DriveConstants.kBumpTurnToleranceDeg)) {
                        if ((targetGoal - degree) < 0) {
                            omega = (1.0 / 20.0) * (-8.0 - (5.0) * Math.log(-1 + (2.0 / (1.0 + omega))));
                        } else {
                            omega = (1.0 / 20.0) * (8.0 - (5.0) * Math.log(-1 + (2.0 / (1.0 + omega))));
                        }
                    } else {
                        omega = omegaSupplier.getAsDouble();
                        omega = Util.handleDeadband(omega, 0.1);
                    }

                    omega = Math.copySign(omega * omega, omega);

                    // Convert to field relative speeds & send command
                    this.setControl(fieldCentricReq
                            .withVelocityX(xJoy * DriveConstants.kDriveMaxSpeed)
                            .withVelocityY(yJoy * DriveConstants.kDriveMaxSpeed)
                            .withRotationalRate(omega * DriveConstants.kDriveMaxAngularRate));
                },
                this);
    }

    public Command autoRotateToHubWhileMoving(Translation2d translation, Supplier<Double> suppliedAngle) {

        class AutoAlignCommand extends Command {

            private double suppliedTargetAngle;
            private Translation2d givenTranslation;

            public AutoAlignCommand(Translation2d givenTranslation, double suppliedTargetAngle) {
                this.addRequirements(Drive.this);
                this.suppliedTargetAngle = suppliedTargetAngle;
                this.givenTranslation = givenTranslation;
            }

            @Override
            public void execute() {
                Logger.recordOutput("Drive/AutoAlignError", getAutoAlignErrorRadian());
                // double omega = DriveConstants.autoAlignPID.calculate(getAutoAlignErrorRadian(), 0);
                double omega = DriveConstants.autoAlignPID.calculate(
                        RobotState.getGlobalPose().getRotation().getRadians(), suppliedTargetAngle);

                double x = DriveConstants.translationalPID.calculate(
                        RobotState.getGlobalPose().getX(), givenTranslation.getX());
                double y = DriveConstants.translationalPID.calculate(
                        RobotState.getGlobalPose().getY(), givenTranslation.getY());

                Drive.this.setControl(new SwerveRequest.FieldCentric()
                        .withVelocityX(-x)
                        .withVelocityY(-y)
                        .withRotationalRate(omega));
            }

            @Override
            public void end(boolean interrupt) {
                DriveConstants.autoAlignPID.reset();
            }

            @Override
            public boolean isFinished() {
                return DriveConstants.autoAlignPID.atSetpoint() && DriveConstants.translationalPID.atSetpoint();
            }
        }
        return new AutoAlignCommand(translation, suppliedAngle.get());
    }

    public Command autoClimb(ClimbSide side) {
        climbSide = side;
        switch (side) {
            case LEFT:
                return pathBuilder
                        .build(DriveConstants.LeftClimbPath)
                        .withName("Left Climb")
                        .andThen(Commands.runOnce(() -> {
                            climbSide = ClimbSide.NONE;
                            System.out.println("Climb Ended");
                        }));
            case RIGHT:
                return pathBuilder
                        .build(DriveConstants.RightClimbPath)
                        .withName("Climb")
                        .andThen(Commands.runOnce(() -> {
                            climbSide = ClimbSide.NONE;
                            System.out.println("Climb Ended");
                        }));
            default:
                return Commands.runOnce(() -> {}, this);
        }
    }

    public Command neutral_to_alliance_path(ClimbSide side) {
        climbSide = side;
        Path path = DriveConstants.neutral_to_alliance.copy();
        switch (side) {
            case LEFT:
                return pathBuilder.build(path);
            case RIGHT:
                path.mirror();
                return pathBuilder.build(path);
            default:
                return Commands.none();
        }
    }

    public Command autoClimbFromPose(ClimbSide side) {
        climbSide = side;
        Pose2d pose = RobotState.getGlobalPose();
        if (FieldUtils.isRedAlliance()) {
            pose = FlippingUtil.flipFieldPose(RobotState.getGlobalPose());
        }
        switch (side) {
            case LEFT:
                return pathBuilder
                        .build(new Path(
                                DriveConstants.constraints,
                                new Path.Waypoint(pose, 0.1),
                                new Path.RotationTarget(new Rotation2d(0), 0.1),
                                new Path.RotationTarget(new Rotation2d(0), 0.5),
                                new Path.Waypoint(DriveConstants.leftPreClimbPose, 0.1),
                                new Path.RotationTarget(new Rotation2d(0), 0.1),
                                new Path.Waypoint(
                                        DriveConstants.leftSlamClimbPose,
                                        edu.wpi.first.math.util.Units.inchesToMeters(9.9)),
                                new Path.EventTrigger(1.0, "BoxClimb"),
                                new Path.Waypoint(DriveConstants.leftClimbPose)))
                        .withName("Left Climb")
                        .andThen(Commands.runOnce(() -> {
                            climbSide = ClimbSide.NONE;
                            System.out.println("Climb Ended");
                        }));
            case RIGHT:
                System.out.println("Generating climb path");
                return pathBuilder
                        .build(new Path(
                                DriveConstants.constraints,
                                new Path.Waypoint(pose, 0.1),
                                new Path.RotationTarget(new Rotation2d(0), 0.1),
                                new Path.RotationTarget(new Rotation2d(0), 0.5),
                                new Path.Waypoint(DriveConstants.rightPreClimbPose, 0.1),
                                new Path.RotationTarget(new Rotation2d(0), 0.1),
                                new Path.Waypoint(
                                        DriveConstants.rightSlamClimbPose,
                                        edu.wpi.first.math.util.Units.inchesToMeters(9.9)),
                                new Path.EventTrigger(1.0, "BoxClimb"),
                                new Path.Waypoint(DriveConstants.rightClimbPose)))
                        .withName("Climb")
                        .andThen(Commands.runOnce(() -> {
                            climbSide = ClimbSide.NONE;
                            System.out.println("Climb Ended");
                        }));
            default:
                return Commands.runOnce(() -> {}, this);
        }
    }

    public FollowPath.Builder getPathBuilder() {
        return pathBuilder;
    }

    /**
     * Follows a BLine path while dynamically targeting a rotation angle during the final portion.
     * BLine controls all translation; rotation is overridden by autoAlignPID when remaining
     * path distance drops below the given threshold.
     */
    public Command followPath(Path path) {
        FollowPath builtPath = pathBuilder.build(path);
        return Commands.sequence(
                        Commands.runOnce(() -> {
                            activeFollowPathCommand = builtPath;
                        }),
                        builtPath)
                .finallyDo(() -> {
                    activeFollowPathCommand = null;
                    rotationOverrideSupplier = null;
                    rotationOverrideDistanceThreshold = 0.0;
                    DriveConstants.autoAlignPID.reset();
                });
    }

    /**
     * Follows a BLine path while dynamically targeting a rotation angle during the final portion.
     * BLine controls all translation; rotation is overridden by autoAlignPID when remaining
     * path distance drops below the given threshold.
     */
    public Command followPathWithRotationTarget(
            Path path, Supplier<Double> rotationTarget, double distanceThresholdMeters) {
        FollowPath builtPath = pathBuilder.build(path);
        return Commands.sequence(
                        Commands.runOnce(() -> {
                            activeFollowPathCommand = builtPath;
                            rotationOverrideSupplier = rotationTarget;
                            rotationOverrideDistanceThreshold = distanceThresholdMeters;
                            builtPath.setExternalRotationAtSetpoint(this::isAutoAlignAtSetpoint);
                        }),
                        builtPath)
                .finallyDo(() -> {
                    activeFollowPathCommand = null;
                    rotationOverrideSupplier = null;
                    rotationOverrideDistanceThreshold = 0.0;
                    DriveConstants.autoAlignPID.reset();
                });
    }

    /**
     * Follows a BLine path while dynamically rotating to face the alliance hub during the final
     * portion. Hub angle is recomputed each cycle from the robot's current pose.
     */
    public Command followPathWithHubRotation(Path path, double distanceThresholdMeters) {
        return followPathWithRotationTarget(
                path,
                () -> {
                    Pose2d currentPose = RobotState.getGlobalPose();
                    Translation2d hubPose =
                            Util.isRedSide() ? FieldConstants.Hub.redHubCenter2d : FieldConstants.Hub.blueHubCenter2d;
                    // Rear-firing: point robot heading away from hub so the back faces it.
                    return Math.atan2(currentPose.getY() - hubPose.getY(), currentPose.getX() - hubPose.getX());
                },
                distanceThresholdMeters);
    }

    /**
     * Follows a BLine path while applying shoot-on-the-move drivetrain constraints
     * during the final portion. When remaining path distance drops below the threshold:
     * - Rotation targets the virtual hub (accounting for robot velocity)
     * - Omega is low-pass filtered for smooth aim
     * - Linear velocity is polar-limited relative to the hub
     * - Center-of-rotation offsets to the shooter for fine alignment
     * - SOTM velocity is stored in RobotState for ShooterManager ballistic prediction
     */
    public Command followPathWithSOTMHubRotation(Path path, double distanceThresholdMeters) {
        FollowPath builtPath = pathBuilder.build(path, this::isAutoAlignAtSetpoint);
        return Commands.sequence(
                        Commands.runOnce(() -> {
                            activeFollowPathCommand = builtPath;
                            rotationOverrideSupplier = null;
                            rotationOverrideDistanceThreshold = 0.0;
                            sotmOverrideActive = true;
                            sotmOverrideDistanceThreshold = distanceThresholdMeters;
                            sotmFilteredOmega = 0.0;
                            DriveConstants.autoAlignPID.reset();
                        }),
                        builtPath)
                .finallyDo(() -> {
                    activeFollowPathCommand = null;
                    rotationOverrideSupplier = null;
                    rotationOverrideDistanceThreshold = 0.0;
                    sotmOverrideActive = false;
                    sotmOverrideDistanceThreshold = 0.0;
                    sotmFilteredOmega = 0.0;
                    DriveConstants.autoAlignPID.reset();
                    robotState.setSotmSetpointVelocity(new ChassisSpeeds());
                });
    }

    public double distanceToHub() {
        Translation2d hubPose =
                Util.isRedSide() ? FieldConstants.Hub.redHubCenter2d : FieldConstants.Hub.blueHubCenter2d;
        return RobotState.getGlobalPose().getTranslation().getDistance(hubPose);
    }
}
