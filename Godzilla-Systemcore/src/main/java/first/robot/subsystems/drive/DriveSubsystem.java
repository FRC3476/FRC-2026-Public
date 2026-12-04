package first.robot.subsystems.drive;

import first.robot.subsystems.vision.VisionConstants;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.swerve.*;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest.ApplyRobotVelocity;
import first.lib.time.RobotTime;
import first.lib.util.pathplanner.auto.AutoBuilder;
import first.lib.util.pathplanner.config.PIDConstants;
import first.lib.util.pathplanner.config.RobotConfig;
import first.lib.util.pathplanner.controllers.PPHolonomicDriveController;
import first.lib.util.simulation.MapleSimSwerveDrivetrain;
import first.robot.RobotState;
import first.robot.generated.TunerConstants;
import first.robot.subsystems.vision.VisionFieldPoseEstimate;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.Units;

/**
 * The {@code DriveSubsystem} controls the robot's swerve drive base. It handles all driving operations, including
 * manual control, autonomous path following, and integration with sensors and vision systems.
 */
public class DriveSubsystem extends SubsystemBase {
  DriveIO io;

  DriveIOInputsAutoLogged inputs = new DriveIOInputsAutoLogged();

  DriveViz telemetry = new DriveViz(DriveConstants.kDriveMaxSpeed);

  RobotState robotState;

  // Controller controller;

  private final ApplyRobotVelocity stopRequest = new ApplyRobotVelocity().withDriveRequestType(
      DriveRequestType.OpenLoopVoltage);

  private final ApplyRobotVelocity pathplannerAutoRequest = new ApplyRobotVelocity()
      .withDriveRequestType(DriveRequestType.Velocity)
      .withDesaturateWheelVelocities(true);

  RobotConfig config;

  public DriveSubsystem(DriveIO io, RobotState robotState) {
    this.io = io;
    this.robotState = robotState;

    try {
      config = RobotConfig.fromGUISettings();
    } catch (Exception e) {
      // Handle exception as needed
      e.printStackTrace();
    }

    configurePathPlanner();
  }

  private ChassisVelocities applyDeadband(ChassisVelocities input) {
    if (Math.hypot(input.vx, input.vy) < 0.05) {
      input.vx = input.vy = 0.0;
    }
    if (Math.abs(input.omega) < 0.05) {
      input.omega = 0.0;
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
        && Units.MetersPerSecond.of(Math.hypot(inputs.Velocity.vx, inputs.Velocity.vy))
            .lte(DriveConstants.SCORING_MAX_LINEAR_VELOCITY)
        && Units.RadiansPerSecond.of(Math.abs(inputs.Velocity.omega))
            .lte(DriveConstants.SCORING_MAX_ANGULAR_VELOCITY);
  }

  @Override
  public void periodic() {
    double timestamp = RobotTime.getTimestampSeconds();
    io.readInputs(inputs);
    io.updateOperatorPerspective();
    telemetry.telemeterize(inputs);
    Logger.processInputs("DriveInputs", inputs);
    io.logModules(inputs);

    // Send robot orientation to Limelights for MegaTag2
    sendRobotOrientationToLimelights();

    robotState.incrementIterationCount();
    if (org.wpilib.driverstation.RobotState.isDisabled()) {
      configureStandardDevsForDisabled();
    } else {
      configureStandardDevsForEnabled();
    }
    Logger.recordOutput("Drive/latencyPeriodicSec", RobotTime.getTimestampSeconds() - timestamp);
    Logger.recordOutput(
        "Drive/currentCommand",
        (getCurrentCommand() == null) ? "Default" : getCurrentCommand().getName());
  }

  private void configurePathPlanner() {

    double driveBaseRadius = 0.3175;
    // Configure AutoBuilder last
    AutoBuilder.configure(
        () -> this.inputs.Pose, // Robot pose supplier
        (pose) -> {
          resetOdometry(pose);
        }, // Method to reset odometry (will be called if your auto has a starting pose)
        () -> robotState
            .getLatestFusedRobotRelativeChassisSpeed(), // ChassisVelocities supplier. MUST BE
        // ROBOT
        // RELATIVE
        (speeds, feedFowards) -> this.setControl(
            pathplannerAutoRequest.withVelocity(
                speeds)), // Method that will drive the robot given ROBOT RELATIVE
        // ChassisVelocities. Also optionally outputs individual module
        // feedforwards
        new PPHolonomicDriveController( // PPHolonomicController is the built in path following
            // controller for holonomic drive trains
            new PIDConstants(5.0, 0.0, 0.0), // Translation PID constants
            new PIDConstants(5.0, 0.0, 0.0) // Rotation PID constants
        ),
        config, // The robot configuration
        () -> {
          // Boolean supplier that controls when the path will be mirrored for the red alliance
          // This will flip the path being followed to the red side of the field.
          // THE ORIGIN WILL REMAIN ON THE BLUE SIDE

          var alliance = MatchState.getAlliance();
          if (alliance.isPresent()) {
            return alliance.get() == Alliance.RED;
          }
          return false;
        },
        this // Reference to this subsystem to set requirements
    );
  }

  public void resetOdometry(Pose2d pose) {
    io.resetOdometry(pose);
  }

  public void setControl(SwerveRequest request) {
    io.setControl(request);
  }

  // API
  public Translation2d[] getModuleLocations() {
    return io.getModuleLocations();
  }

  public double getOdometryFrequency() {
    return io.getOdometryFrequency();
  }

  public Rotation2d getOperatorForwardDirection() {
    return io.getOperatorForwardDirection();
  }

  /** Sim only: listens to each maple-sim physics step (true pose and velocity). Returns false off maple-sim. */
  public boolean setSimPhysicsListener(DriveIOSim.SimPhysicsListener listener) {
    if (io instanceof DriveIOSim sim && sim.getMapleSimDrive() != null) {
      sim.setSimPhysicsListener(listener);
      return true;
    }
    return false;
  }

  public DoubleSupplier createOdometryThreadYawRate() {
    return io.createOdometryThreadYawRate();
  }

  /** Latest drivetrain pose estimate (field frame), refreshed once per robot loop. */
  public Pose2d getPose() {
    return inputs.Pose;
  }

  /** Latest gyro roll and pitch (rad), refreshed once per robot loop. */
  public double getGyroRollRadians() {
    return inputs.gyroRoll;
  }

  public double getGyroPitchRadians() {
    return inputs.gyroPitch;
  }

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

  /** Sends robot gyro orientation to Limelights for MegaTag2 pose estimation. */
  private void sendRobotOrientationToLimelights() {
    // Convert radians to degrees for Limelight API
    double yawDegrees = inputs.Pose.getRotation().getDegrees();

    // Send to both Limelights
    first.robot.subsystems.vision.LimelightHelpers.SetRobotOrientation(
        VisionConstants.kLimelightATableName, yawDegrees, 0, 0, 0, 0, 0);

    first.robot.subsystems.vision.LimelightHelpers.SetRobotOrientation(
        VisionConstants.kLimelightBTableName, yawDegrees, 0, 0, 0, 0, 0);
  }

  public MapleSimSwerveDrivetrain getMapleSimDrive() {
    if (io instanceof DriveIOSim) {
      return ((DriveIOSim) io).getMapleSimDrive();
    }
    return null;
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
}
