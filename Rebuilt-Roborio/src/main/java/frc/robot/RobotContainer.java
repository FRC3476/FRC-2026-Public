// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.config.ConfigConstants;
import frc.config.RobotConfig.Subsystem;
import frc.lib.BLine.FollowPath;
import frc.lib.subsystems.FlywheelIO;
import frc.lib.subsystems.IOFactory;
import frc.lib.subsystems.MotorIO;
import frc.lib.subsystems.canDevice.CanCoderIO;
import frc.lib.subsystems.real.FlywheelSubsystemConfig;
import frc.lib.subsystems.real.ServoMotorSubsystemConfig;
import frc.lib.subsystems.real.ServoMotorSubsystemWithCanCoderConfig;
import frc.lib.subsystems.real.ServoMotorSubsystemWithFollowersConfig;
import frc.lib.util.Controls.StreamDeck.StreamDeck;
import frc.robot.autos.DoubleSwipeAgainstHub;
import frc.robot.autos.DoubleSwipeAgainstHubMirrored;
import frc.robot.autos.DoubleSwipeCenter;
import frc.robot.autos.DoubleSwipeCenterMirrored;
import frc.robot.autos.DoubleSwipeCross;
import frc.robot.autos.DoubleSwipeCrossMirrored;
import frc.robot.autos.DoubleSwipeDoubleAggro;
import frc.robot.autos.DoubleSwipeDoubleAggroMirrored;
import frc.robot.autos.DoubleSwipeFar;
import frc.robot.autos.DoubleSwipeMirrored;
import frc.robot.autos.DoubleSwipeNear;
import frc.robot.autos.DoubleSwipeNearMirrored;
import frc.robot.autos.OnlyTrench;
import frc.robot.autos.OnlyTrenchMirrored;
import frc.robot.autos.TrenchBumpBump;
import frc.robot.autos.TrenchBumpBumpMirrored;
import frc.robot.autos.TrenchClimb;
import frc.robot.autos.TrenchClimbMirrored;
import frc.robot.autos.TrenchSwipeHub;
import frc.robot.autos.TrenchSwipeHubMirrored;
import frc.robot.autos.TripleTrench;
import frc.robot.autos.TripleTrenchMirrored;
import frc.robot.autos.TripleTrenchNear;
import frc.robot.autos.TripleTrenchNearMirrored;
import frc.robot.humanControls.DriverControls;
import frc.robot.humanControls.ElasticTabs;
import frc.robot.humanControls.StreamdeckControls;
import frc.robot.subsystems.box.Box;
import frc.robot.subsystems.box.BoxConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.drive.DriveConstants.ClimbSide;
import frc.robot.subsystems.drive.IO.DriveIODisabled;
import frc.robot.subsystems.drive.IO.DriveIOHardware;
import frc.robot.subsystems.drive.IO.DriveIOSim;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.feeder.FeederConstants;
import frc.robot.subsystems.feeder.FeederConstants.FeederState;
import frc.robot.subsystems.feeder.FeederManager;
import frc.robot.subsystems.hopper.Hopper;
import frc.robot.subsystems.hopper.HopperConstants;
import frc.robot.subsystems.hopper.HopperConstants.HopperState;
import frc.robot.subsystems.hopper.HopperManager;
import frc.robot.subsystems.intake.IntakeConstants;
import frc.robot.subsystems.intake.IntakeManager;
import frc.robot.subsystems.intake.IntakeManager.IntakeState;
import frc.robot.subsystems.intake.IntakePivot;
import frc.robot.subsystems.intake.IntakeRoller;
import frc.robot.subsystems.led.Led;
import frc.robot.subsystems.led.LedIODisabled;
import frc.robot.subsystems.led.LedIOStandard;
import frc.robot.subsystems.shooter.Hood;
import frc.robot.subsystems.shooter.HoodConstants;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.subsystems.shooter.ShooterManager;
import frc.robot.subsystems.vision.IOAprilTag.VisionIOAprilTagDisabled;
import frc.robot.subsystems.vision.IOAprilTag.VisionIOAprilTagHardware;
import frc.robot.subsystems.vision.IOAprilTag.VisionIOAprilTagSim;
import frc.robot.subsystems.vision.IOObjDetection.VisionIOObjDetectionDisabled;
import frc.robot.subsystems.vision.IOObjDetection.VisionIOObjDetectionHardware;
import frc.robot.subsystems.vision.IOObjDetection.VisionIOObjDetectionSim;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionIOAprilTag;
import frc.robot.subsystems.vision.VisionIOObjDetection;
import frc.robot.viz.RobotVisualization;
import java.util.Arrays;

public class RobotContainer {

    private final IntakeRoller intakeRoller;
    private final IntakePivot intakePivot;
    private final IntakeManager intakeManager;

    private final Box box;

    private final Hopper hopper;
    private final HopperManager hopperManager;

    private final Feeder feeder;
    private final FeederManager feederManager;

    private final Shooter shooter;
    private final Hood hood;
    private final ShooterManager shooterManager;

    private final RobotVisualization visualization;

    private final Drive drive;
    private final Vision vision;
    private final Led led;
    private final RobotState robotState;

    private final Trigger stopShootingTrigger;

    private final CommandXboxController controller = new CommandXboxController(0);
    private final StreamDeck streamdeck = new StreamDeck();
    private final SendableChooser<Command> autoChooser = new SendableChooser<>();

    public RobotContainer() {
        robotState = new RobotState();

        intakeRoller = buildIntakeRoller();
        intakePivot = buildIntakePivot();

        box = buildBox();

        hopper = buildHopper();

        hood = buildHood();
        shooter = buildShooter();

        feeder = buildFeeder();

        drive = buildDrive();
        vision = buildVision(drive);
        if (isDisabled(Subsystem.VISION_APRILTAG) && isDisabled(Subsystem.VISION_OBJECTDETECTION))
            vision.setUseVision(false);
        led = buildLed();

        intakeManager = buildIntakeManager(this);
        hopperManager = buildHopperManager(this);
        shooterManager = buildShooterManager(this, robotState);
        feederManager = buildFeederManager(this);

        stopShootingTrigger = new Trigger(() -> shooterManager.isShooting());
        stopShootingTrigger.onFalse(shooterManager.endShootingCycle());

        FollowPath.registerEventTrigger("BoxClimb", box.setClimb());
        FollowPath.registerEventTrigger("intakeOn", intakeManager.deployIntake());
        FollowPath.registerEventTrigger("intakeOff", intakeManager.stopRoller());
        FollowPath.registerEventTrigger("boxExtend", box.setExtend());
        FollowPath.registerEventTrigger("boxStow", box.setPushingStow());
        FollowPath.registerEventTrigger(
                "feederReverse",
                Commands.sequence(
                        feederManager.revFeederShoot(),
                        Commands.waitSeconds(FeederConstants.feederRevTime + 1),
                        feederManager.stopFeederShoot()));
        FollowPath.registerEventTrigger("feederStop", feederManager.stopFeederShoot());
        FollowPath.registerEventTrigger(
                "shooterReverse",
                Commands.sequence(
                        shooterManager.revShooter(),
                        Commands.waitSeconds(ShooterConstants.shooterRevTime + 1),
                        shooterManager.stopShooting()));
        FollowPath.registerEventTrigger("shooterStop", shooterManager.stopShooting());
        FollowPath.registerEventTrigger(
                "autoShoot",
                Commands.parallel(
                                shooterManager.startShooting(),
                                feederManager.startFeederShoot(),
                                Commands.sequence(
                                        Commands.waitUntil(() -> (shooter.isAtSetpoint()
                                                && feeder.isAtSetpoint()
                                                && drive.isAutoAlignAtSetpoint())),
                                        intakeManager.pushIntakeUP()),
                                Commands.sequence(
                                                Commands.waitUntil(() -> (shooter.isAtSetpoint()
                                                        && feeder.isAtSetpoint()
                                                        && (drive.isAutoAlignAtSetpoint()))),
                                                Commands.parallel(hopperManager.runHopper())
                                                        .until(() -> !shooter.isAtSetpoint()
                                                                || !feeder.isAtSetpoint()
                                                                || !drive.isAutoAlignAtSetpoint()))
                                        .repeatedly()
                                        .finallyDo(() -> {
                                            shooterManager.setShooting(false);
                                            feederManager.setFeederState(FeederState.IDLE);
                                            hopperManager.setHopperState(HopperState.IDLE);
                                            intakeManager.setIntakeState(IntakeState.DOWNSTOPPED);
                                        }))
                        .onlyWhile(() -> shooter.getIsShooting())
                        .beforeStarting(Commands.sequence(
                                hopperManager.reverseHopper(),
                                new WaitCommand(HopperConstants.hopperRevTime),
                                hopperManager.stopHopper())));

        FollowPath.registerEventTrigger(
                "autoShootWithWait",
                Commands.parallel(
                                shooterManager.startShooting(),
                                feederManager.startFeederShoot(),
                                Commands.sequence(
                                        Commands.waitUntil(() -> (shooter.isAtSetpoint()
                                                && feeder.isAtSetpoint()
                                                && drive.isAutoAlignAtSetpoint())),
                                        Commands.parallel(
                                                intakeManager.pushIntakeUP(),
                                                Commands.waitSeconds(3).finallyDo(() -> {
                                                    RobotState.isDoneShooting = true;
                                                }))),
                                Commands.sequence(
                                                Commands.waitUntil(() -> (shooter.isAtSetpoint()
                                                        && feeder.isAtSetpoint()
                                                        && (drive.isAutoAlignAtSetpoint()))),
                                                Commands.parallel(hopperManager.runHopper())
                                                        .until(() -> !shooter.isAtSetpoint()
                                                                || !feeder.isAtSetpoint()
                                                                || !drive.isAutoAlignAtSetpoint()))
                                        .repeatedly()
                                        .finallyDo(() -> {
                                            shooterManager.setShooting(false);
                                            feederManager.setFeederState(FeederState.IDLE);
                                            hopperManager.setHopperState(HopperState.IDLE);
                                            intakeManager.setIntakeState(IntakeState.DOWNSTOPPED);
                                        }))
                        .onlyWhile(() -> shooter.getIsShooting())
                        .beforeStarting(Commands.sequence(
                                hopperManager.reverseHopper(),
                                new WaitCommand(HopperConstants.hopperRevTime),
                                hopperManager.stopHopper())));

        // FollowPath.registerEventTrigger(
        //         "Shoot",
        //         shooterManager
        //                 .startShooting()
        //                 // .deadlineFor(drive.autoRotateToHub())
        //                 .withName("Shoot"));
        // FollowPath.registerEventTrigger("Stop Shoot", shooterManager.stopShooting());
        visualization = new RobotVisualization(this);
        configureDefaults();
        configureBindings();
        // ElasticTabs and StreamDeck deferred to staged NT init in Robot.java
        configureAutoChooser();
        setInitialPosition();

        System.out.print(ConfigConstants.robotIdentity);
    }

    private void configureDefaults() {
        drive.setDefaultCommand(drive.joystickDrive(
                () -> -controller.getLeftY(),
                () -> -controller.getLeftX(),
                () -> -controller.getRightX(),
                () -> -controller.getRightY(),
                this));
        led.setDefaultCommand(led.ledDefault(this, robotState));
    }

    /** Helper method to check if a subsystem is enabled in the current robot configuration. */
    @SuppressWarnings("unused")
    private boolean isEnabled(Subsystem subsystem) {
        return ConfigConstants.ROBOT_CONFIG.isEnabled(subsystem);
    }

    /** Helper method to check if a subsystem is disabled in the current robot configuration. */
    private boolean isDisabled(Subsystem subsystem) {
        return ConfigConstants.ROBOT_CONFIG.isDisabled(subsystem);
    }

    private void configureBindings() {
        new DriverControls(this);
        // StreamdeckControls deferred to initializeStreamDeck() — staged NT init
    }

    /** Stage 2: Initialize Elastic dashboard tabs (deferred ~1.5s after boot). */
    public void initializeElasticDashboard() {
        new ElasticTabs(this, robotState);
    }

    /** Stage 3: Initialize StreamDeck bindings (deferred ~3.0s after boot). */
    public void initializeStreamDeck() {
        new StreamdeckControls(this);
    }

    private void setInitialPosition() {
        if (RobotBase.isSimulation()) {
            drive.resetOdometry(new Pose2d(4, 5.5, new Rotation2d()));
        }
    }

    private void configureAutoChooser() {
        autoChooser.setDefaultOption("Do Nothing", Commands.none());

        // autoChooser.addOption("HPS to Depot Auto", new hpsToDepot(this).getAutoCommand());
        autoChooser.addOption("Full Left", new DoubleSwipeFar(this).getAutoCommand());
        autoChooser.addOption("Full Right", new DoubleSwipeMirrored(this).getAutoCommand());
        autoChooser.addOption("InsideOut Left", new DoubleSwipeCenter(this).getAutoCommand());
        autoChooser.addOption("InsideOut Right", new DoubleSwipeCenterMirrored(this).getAutoCommand());

        autoChooser.addOption("CROSS Left", new DoubleSwipeCross(this).getAutoCommand());
        autoChooser.addOption("CROSS Right", new DoubleSwipeCrossMirrored(this).getAutoCommand());
        autoChooser.addOption("NEAR Left", new DoubleSwipeNear(this).getAutoCommand());
        autoChooser.addOption("NEAR Right", new DoubleSwipeNearMirrored(this).getAutoCommand());
        autoChooser.addOption("Trench Bump Trench Left", new TrenchSwipeHub(this).getAutoCommand());
        autoChooser.addOption("Trench Bump Trench Right", new TrenchSwipeHubMirrored(this).getAutoCommand());
        autoChooser.addOption("Trench Trench Trench Left", new TripleTrench(this).getAutoCommand());
        autoChooser.addOption("Trench Trench Trench Right", new TripleTrenchMirrored(this).getAutoCommand());
        autoChooser.addOption("Trench Trench Trench Near Left", new TripleTrenchNear(this).getAutoCommand());
        autoChooser.addOption("Trench Trench Trench Near Right", new TripleTrenchNearMirrored(this).getAutoCommand());
        autoChooser.addOption("Only Trench Left", new OnlyTrench(this).getAutoCommand());
        autoChooser.addOption("Only Trench Right", new OnlyTrenchMirrored(this).getAutoCommand());
        autoChooser.addOption("Trench Bump Bump Left", new TrenchBumpBump(this).getAutoCommand());
        autoChooser.addOption("Trench Bump Bump Right", new TrenchBumpBumpMirrored(this).getAutoCommand());
        autoChooser.addOption("Trench Climb Left", new TrenchClimb(this).getAutoCommand());
        autoChooser.addOption("Trench Climb Right", new TrenchClimbMirrored(this).getAutoCommand());
        autoChooser.addOption(
                "Trench Climb Left with Timeout",
                new TrenchClimb(this).getAutoClimbWithCutoffCommand(ClimbSide.LEFT, 16));
        autoChooser.addOption(
                "Trench Climb Right with Timeout",
                new TrenchClimbMirrored(this).getAutoClimbWithCutoffCommand(ClimbSide.RIGHT, 16));
        // autoChooser.addOption(
        //         "Trnech Climb Left with Right Climb with Timeout",
        //         new TrenchClimb(this).getAutoClimbWithCutoffCommand(ClimbSide.RIGHT, 15));
        // autoChooser.addOption(
        //         "Trnech Climb Right with Left Climb with Timeout",
        //         new TrenchClimbMirrored(this).getAutoClimbWithCutoffCommand(ClimbSide.LEFT, 15));

        autoChooser.addOption("InsideOut Aggro LEFT", new DoubleSwipeAgainstHub(this).getAutoCommand());
        autoChooser.addOption("InsideOut Aggro RIGHT", new DoubleSwipeAgainstHubMirrored(this).getAutoCommand());
        autoChooser.addOption(
                "InsideOut Aggro RIGHT CLIMB 2 sec",
                new DoubleSwipeAgainstHubMirrored(this).getAutoClimbWithCutoffCommand(ClimbSide.RIGHT, 18));
        autoChooser.addOption(
                "InsideOut Aggro RIGHT CLIMB AFTER",
                new DoubleSwipeAgainstHubMirrored(this).getAutoClimbAfterPathCommand(ClimbSide.RIGHT));
        autoChooser.addOption(
                "InsideOut Aggro LEFT CLIMB 2 sec",
                new DoubleSwipeAgainstHubMirrored(this).getAutoClimbWithCutoffCommand(ClimbSide.LEFT, 18));
        autoChooser.addOption(
                "InsideOut Aggro LEFT CLIMB AFTER",
                new DoubleSwipeAgainstHubMirrored(this).getAutoClimbAfterPathCommand(ClimbSide.LEFT));

        autoChooser.addOption("InsideOut Aggro Double LEFT", new DoubleSwipeDoubleAggro(this).getAutoCommand());
        autoChooser.addOption(
                "InsideOut Aggro Double RIGHT", new DoubleSwipeDoubleAggroMirrored(this).getAutoCommand());

        // DEAD/TESTING AUTOS:

        // autoChooser.addOption("Over Bump Auto", new AutoExampleA(this).getAutoCommand());
        // autoChooser.addOption("Translational PID Tuning", new PIDTuningAuto(this).getAutoCommand());
        // autoChooser.addOption("Rotational PID Tuning", new RotationalPIDTuning(this).getAutoCommand());
        // autoChooser.addOption("CrossTrack PID Tuning", new CrossPIDTuning(this).getAutoCommand());

        // autoChooser.addOption("Loop Auto RED", new LoopAutoRED(this).getAutoCommand());
        // autoChooser.addOption("Depot Loop", new depotLoop(this).getAutoCommand());
        // autoChooser.addOption("Depot Test", new depotTest(this).getAutoCommand());

        SmartDashboard.putData("Auto Chooser", autoChooser);
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }

    public Box getBox() {
        return box;
    }

    public IntakeRoller getIntakeRoller() {
        return intakeRoller;
    }

    public IntakePivot getIntakePivot() {
        return intakePivot;
    }

    public Hopper getHopper() {
        return hopper;
    }

    public Feeder getFeeder() {
        return feeder;
    }

    public Hood getHood() {
        return hood;
    }

    public Shooter getShooter() {
        return shooter;
    }

    public Drive getDrive() {
        return drive;
    }

    public Vision getVision() {
        return vision;
    }

    public Led getLed() {
        return led;
    }

    public RobotVisualization getVisualization() {
        return visualization;
    }

    public IntakeManager getIntakeManager() {
        return intakeManager;
    }

    public HopperManager getHopperManager() {
        return hopperManager;
    }

    public FeederManager getFeederManager() {
        return feederManager;
    }

    public ShooterManager getShooterManager() {
        return shooterManager;
    }

    public CommandXboxController getController() {
        return controller;
    }

    public StreamDeck getStreamDeck() {
        return streamdeck;
    }

    private IntakeRoller buildIntakeRoller() {
        ServoMotorSubsystemWithFollowersConfig config = IntakeConstants.kIntakeRollerConfig;
        boolean disabled = isDisabled(Subsystem.INTAKE_ROLLER);
        MotorIO io = IOFactory.motor(config, disabled);
        MotorIO[] followerIOs = new MotorIO[] {IOFactory.motor(config.followers[0], disabled)};
        return new IntakeRoller(config, io, followerIOs);
    }

    private IntakePivot buildIntakePivot() {
        ServoMotorSubsystemWithCanCoderConfig config = IntakeConstants.kIntakePivotConfig;
        boolean disabled = isDisabled(Subsystem.INTAKE_PIVOT);
        MotorIO io = IOFactory.motor(config, disabled);
        CanCoderIO canCoderIO = IOFactory.canCoder(config, disabled, io);
        return new IntakePivot(config, io, canCoderIO);
    }

    private Box buildBox() {
        ServoMotorSubsystemConfig config = BoxConstants.kBoxConfig;
        boolean disabled = isDisabled(Subsystem.BOX);
        MotorIO io = IOFactory.motor(config, disabled);
        return new Box(config, io);
    }

    private Hopper buildHopper() {
        ServoMotorSubsystemConfig config = HopperConstants.kHopperConfig;
        boolean disabled = isDisabled(Subsystem.HOPPER);
        MotorIO io = IOFactory.motor(config, disabled);
        return new Hopper(config, io);
    }

    private Hood buildHood() {
        ServoMotorSubsystemConfig config = HoodConstants.kHoodConfig;
        boolean disabled = isDisabled(Subsystem.HOOD);
        MotorIO io = IOFactory.motor(config, disabled);
        return new Hood(config, io);
    }

    private Shooter buildShooter() {
        FlywheelSubsystemConfig config = ShooterConstants.kShooterConfig;
        boolean disabled = isDisabled(Subsystem.SHOOTER);
        FlywheelIO io = IOFactory.flywheelLeaderMotor(config, disabled);
        FlywheelIO[] followerIOs =
                new FlywheelIO[] {IOFactory.flywheelFollowerMotor(config.followers[0], disabled, io)};
        return new Shooter(config, io, followerIOs);
    }

    private Feeder buildFeeder() {
        FlywheelSubsystemConfig config = FeederConstants.kFeederConfig;
        boolean disabled = isDisabled(Subsystem.FEEDER);
        FlywheelIO io = IOFactory.flywheelLeaderMotor(config, disabled);
        // Single-motor feeder; dummy follower is always disabled.
        FlywheelIO[] followerIOs = new FlywheelIO[] {IOFactory.flywheelFollowerMotor(config.followers[0], true, io)};
        return new Feeder(config, io, followerIOs);
    }

    private Drive buildDrive() {
        if (isDisabled(Subsystem.DRIVE)) {
            return new Drive(robotState, new DriveIODisabled());
        }
        if (RobotBase.isSimulation()) {
            return new Drive(
                    robotState,
                    new DriveIOSim(
                            robotState,
                            DriveConstants.kDrivetrain.getDriveTrainConstants(),
                            DriveConstants.kDrivetrain.getModuleConstants()));
        }
        return new Drive(
                robotState,
                new DriveIOHardware(
                        robotState,
                        DriveConstants.kDrivetrain.getDriveTrainConstants(),
                        DriveConstants.kDrivetrain.getModuleConstants()));
    }

    private Vision buildVision(Drive drive) {
        var cams = VisionConstants.cameras;

        VisionIOAprilTag[] aprilTagIOs;
        if (isDisabled(Subsystem.VISION_APRILTAG)) {
            aprilTagIOs = new VisionIOAprilTagDisabled[] {new VisionIOAprilTagDisabled()};
        } else if (RobotBase.isSimulation()) {
            aprilTagIOs = Arrays.stream(cams.aprilTagCameras())
                    .map(c -> (VisionIOAprilTag) new VisionIOAprilTagSim(c.name(), c.transform()))
                    .toArray(VisionIOAprilTag[]::new);
        } else {
            aprilTagIOs = Arrays.stream(cams.aprilTagCameras())
                    .map(c -> (VisionIOAprilTag) new VisionIOAprilTagHardware(c.name(), c.transform()))
                    .toArray(VisionIOAprilTag[]::new);
        }

        VisionIOObjDetection fieldIO;
        VisionIOObjDetection hopperIO;

        if (isDisabled(Subsystem.VISION_OBJECTDETECTION)) {
            fieldIO = new VisionIOObjDetectionDisabled();
        } else {
            fieldIO = cams.fieldObjDetectionCamera()
                    .map(c -> RobotBase.isSimulation()
                            ? (VisionIOObjDetection)
                                    new VisionIOObjDetectionSim(c.name(), c.transform(), robotState, true)
                            : (VisionIOObjDetection)
                                    new VisionIOObjDetectionHardware(c.name(), c.transform(), robotState, true))
                    .orElse(new VisionIOObjDetectionDisabled());

            hopperIO = cams.hopperObjDetectionCamera()
                    .map(c -> RobotBase.isSimulation()
                            ? (VisionIOObjDetection)
                                    new VisionIOObjDetectionSim(c.name(), c.transform(), robotState, false)
                            : (VisionIOObjDetection)
                                    new VisionIOObjDetectionHardware(c.name(), c.transform(), robotState, false))
                    .orElse(new VisionIOObjDetectionDisabled());
        }
        if (isDisabled(Subsystem.VISION_HOPPERDETECTION)) {
            hopperIO = new VisionIOObjDetectionDisabled();
        } else {
            hopperIO = cams.hopperObjDetectionCamera()
                    .map(c -> RobotBase.isSimulation()
                            ? (VisionIOObjDetection)
                                    new VisionIOObjDetectionSim(c.name(), c.transform(), robotState, false)
                            : (VisionIOObjDetection)
                                    new VisionIOObjDetectionHardware(c.name(), c.transform(), robotState, false))
                    .orElse(new VisionIOObjDetectionDisabled());
        }

        return new Vision(robotState, drive, aprilTagIOs, fieldIO, hopperIO);
    }

    private Led buildLed() {
        if (isDisabled(Subsystem.LED)) {
            return new Led(new LedIODisabled(), robotState);
        }
        return new Led(new LedIOStandard() {}, robotState);
    }

    private IntakeManager buildIntakeManager(RobotContainer container) {
        return new IntakeManager(container);
    }

    private HopperManager buildHopperManager(RobotContainer container) {
        return new HopperManager(container);
    }

    private ShooterManager buildShooterManager(RobotContainer container, RobotState robotState) {
        return new ShooterManager(container, robotState);
    }

    private FeederManager buildFeederManager(RobotContainer container) {
        return new FeederManager(container);
    }
}
