// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.config.ConfigConstants;
import frc.config.RobotConfig.Subsystem;
import frc.lib.subsystems.FlywheelIO;
import frc.lib.subsystems.IOFactory;
import frc.lib.subsystems.MotorIO;
import frc.lib.subsystems.canDevice.CanCoderIO;
import frc.lib.subsystems.real.FlywheelSubsystemConfig;
import frc.lib.subsystems.real.ServoMotorSubsystemConfig;
import frc.lib.subsystems.real.ServoMotorSubsystemWithCanCoderConfig;
import frc.lib.util.Controls.StreamDeck.StreamDeck;
import frc.robot.autos.AutonomousEvents;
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
import frc.robot.autos.DoubleTrench;
import frc.robot.autos.DoubleTrenchAggressive;
import frc.robot.autos.DoubleTrenchAggressiveMirrored;
import frc.robot.autos.DoubleTrenchMirrored;
import frc.robot.autos.OnlyTrench;
import frc.robot.autos.OnlyTrenchMirrored;
import frc.robot.autos.TrenchBumpBump;
import frc.robot.autos.TrenchBumpBumpMirrored;
import frc.robot.autos.TrenchClimb;
import frc.robot.autos.TrenchClimbMirrored;
import frc.robot.autos.TrenchInsideOut;
import frc.robot.autos.TrenchSwipeHub;
import frc.robot.autos.TrenchSwipeHubMirrored;
import frc.robot.autos.TripleTrench;
import frc.robot.autos.TripleTrenchMirrored;
import frc.robot.autos.TrenchInsideOutMirrored;
import frc.robot.humanControls.DriverControls;
import frc.robot.humanControls.DriverXboxController;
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
import frc.robot.subsystems.shooter.HoodSensorIO;
import frc.robot.subsystems.shooter.HoodSensorIODisabled;
import frc.robot.subsystems.shooter.HoodSensorIOHardware;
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
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.WaitCommand;
import org.wpilib.command2.button.Trigger;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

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
  private final AutonomousEvents autonomousEvents;

  // Match the DS application sending the packets, regardless of the controller's USB host OS.
  private final DriverXboxController controller =
      new DriverXboxController(0, DriverXboxController.Layout.FIRST_DS);
  private final LoggedNetworkChooser<DriverXboxController.Layout> controllerLayoutChooser =
      new LoggedNetworkChooser<>("/SmartDashboard/Driver Controller Layout");
  private final StreamDeck streamdeck = new StreamDeck();
  private final LoggedNetworkChooser<Command> autoChooser =
      new LoggedNetworkChooser<>("/SmartDashboard/Auto Chooser");

  public RobotContainer() {
    controllerLayoutChooser.add("FIRST DS", DriverXboxController.Layout.FIRST_DS);
    controllerLayoutChooser.addDefault("NI DS", DriverXboxController.Layout.NI_DS);

    robotState = new RobotState();

    intakeRoller = buildIntakeRoller();
    intakePivot = buildIntakePivot();

    box = buildBox();

    hopper = buildHopper();

    hood = buildHood();
    shooter = buildShooter();

    feeder = buildFeeder();
    shooter.setFeedingSupplier(() -> feeder.getVelocitySetpoint() > 0);

    drive = buildDrive();
    vision = buildVision(drive);
    if (isDisabled(Subsystem.VISION_APRILTAG) && isDisabled(Subsystem.VISION_OBJECTDETECTION))
      vision.setUseVision(false);
    led = buildLed();

    intakeManager = new IntakeManager(intakePivot, intakeRoller);
    hopperManager = buildHopperManager(this);
    shooterManager = buildShooterManager(this, robotState);
    feederManager = buildFeederManager(this);
    autonomousEvents = new AutonomousEvents(this::stopAutoMechanisms);

    stopShootingTrigger = new Trigger(() -> shooterManager.isShooting());
    stopShootingTrigger.onFalse(shooterManager.endShootingCycle());

    autonomousEvents.register("BoxClimb", box.setClimb());
    autonomousEvents.register("intakeOn", intakeManager.deployIntake());
    autonomousEvents.register("intakeOff", intakeManager.stopRoller());
    autonomousEvents.register("boxExtend", box.setExtend());
    autonomousEvents.register("boxStow", box.setPushingStow());
    autonomousEvents.register(
        "feederReverse",
        Commands.sequence(
                feederManager.revFeederShoot(),
                Commands.waitSeconds(FeederConstants.feederRevTime + 1),
                feederManager.stopFeederShoot())
            .finallyDo(feederManager::stopFeeder));
    autonomousEvents.register("feederStop", feederManager.stopFeederShoot());
    autonomousEvents.register(
        "shooterReverse",
        Commands.sequence(
            shooterManager.revShooter(),
            Commands.waitSeconds(ShooterConstants.shooterRevTime + 1),
            shooterManager.stopShooting()));
    autonomousEvents.register("shooterStop", shooterManager.stopShooting());
    autonomousEvents.register(
        "autoShoot",
        Commands.parallel(
                shooterManager.startShooting(),
                feederManager.startFeederShoot(),
                Commands.sequence(
                    Commands.waitUntil(
                        () ->
                            (shooter.isAtSetpoint()
                                && feeder.isAtSetpoint()
                                && drive.isAutoAlignAtSetpoint())),
                    intakeManager.pushIntakeUP()),
                Commands.sequence(
                        Commands.waitUntil(
                            () ->
                                (shooter.isAtSetpoint()
                                    && feeder.isAtSetpoint()
                                    && (drive.isAutoAlignAtSetpoint()))),
                        Commands.parallel(hopperManager.runHopper())
                            .until(
                                () ->
                                    !shooter.isAtSetpoint()
                                        || !feeder.isAtSetpoint()
                                        || !drive.isAutoAlignAtSetpoint()))
                    .repeatedly())
            .onlyWhile(() -> shooter.getIsShooting())
            .beforeStarting(
                Commands.sequence(
                    hopperManager.reverseHopper(),
                    new WaitCommand(HopperConstants.hopperRevTime),
                    hopperManager.stopHopper()))
            .finallyDo(this::stopAutoMechanisms));

    autonomousEvents.register(
        "autoShootWithWait",
        Commands.parallel(
                shooterManager.startShooting(),
                feederManager.startFeederShoot(),
                Commands.sequence(
                    Commands.waitUntil(
                        () ->
                            (shooter.isAtSetpoint()
                                && feeder.isAtSetpoint()
                                && drive.isAutoAlignAtSetpoint())),
                    Commands.parallel(
                        intakeManager.pushIntakeUP(),
                        Commands.waitSeconds(4)
                            .finallyDo(
                                () -> {
                                  RobotState.isDoneShooting = true;
                                }))),
                Commands.sequence(
                        Commands.waitUntil(
                            () ->
                                (shooter.isAtSetpoint()
                                    && feeder.isAtSetpoint()
                                    && (drive.isAutoAlignAtSetpoint()))),
                        Commands.parallel(hopperManager.runHopper())
                            .until(
                                () ->
                                    !shooter.isAtSetpoint()
                                        || !feeder.isAtSetpoint()
                                        || !drive.isAutoAlignAtSetpoint()))
                    .repeatedly())
            .onlyWhile(() -> shooter.getIsShooting())
            .beforeStarting(
                Commands.sequence(
                    hopperManager.reverseHopper(),
                    new WaitCommand(HopperConstants.hopperRevTime),
                    hopperManager.stopHopper()))
            .finallyDo(this::stopAutoMechanisms));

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
    drive.setDefaultCommand(
        drive.joystickDrive(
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
    autoChooser.addDefault("Do Nothing", autonomousEvents.wrap(Commands.none()));

    // autoChooser.add("HPS to Depot Auto", new hpsToDepot(this).getAutoCommand());
    addAuto("Full Left", new DoubleSwipeFar(this).getAutoCommand());
    addAuto("Full Right", new DoubleSwipeMirrored(this).getAutoCommand());
    addAuto("InsideOut Left", new DoubleSwipeCenter(this).getAutoCommand());
    addAuto("InsideOut Right", new DoubleSwipeCenterMirrored(this).getAutoCommand());

    addAuto("CROSS Left", new DoubleSwipeCross(this).getAutoCommand());
    addAuto("CROSS Right", new DoubleSwipeCrossMirrored(this).getAutoCommand());
    addAuto("NEAR Left", new DoubleSwipeNear(this).getAutoCommand());
    addAuto("NEAR Right", new DoubleSwipeNearMirrored(this).getAutoCommand());
    addAuto("Trench Bump Trench Left", new TrenchSwipeHub(this).getAutoCommand());
    addAuto("Trench Bump Trench Right", new TrenchSwipeHubMirrored(this).getAutoCommand());
    addAuto("Trench Trench Trench Left", new TripleTrench(this).getAutoCommand());
    addAuto("Trench Trench Trench Right", new TripleTrenchMirrored(this).getAutoCommand());
    addAuto("Double Trench Left", new DoubleTrench(this).getAutoCommand());
    addAuto("Double Trench Right", new DoubleTrenchMirrored(this).getAutoCommand());
    addAuto("Double Trench Aggressive Left", new DoubleTrenchAggressive(this).getAutoCommand());
    addAuto("Double Trench Aggressive Right", new DoubleTrenchAggressiveMirrored(this).getAutoCommand());
    addAuto("Trench Inside Out  Left", new TrenchInsideOut(this).getAutoCommand());
    addAuto(
        "Trench Trench Trench Near Right", new TrenchInsideOutMirrored(this).getAutoCommand());
    addAuto("Only Trench Left", new OnlyTrench(this).getAutoCommand());
    addAuto("Only Trench Right", new OnlyTrenchMirrored(this).getAutoCommand());
    addAuto("Trench Bump Bump Left", new TrenchBumpBump(this).getAutoCommand());
    addAuto("Trench Bump Bump Right", new TrenchBumpBumpMirrored(this).getAutoCommand());
    addAuto("Trench Climb Left", new TrenchClimb(this).getAutoCommand());
    addAuto("Trench Climb Right", new TrenchClimbMirrored(this).getAutoCommand());
    addAuto(
        "Trench Climb Left with Timeout",
        new TrenchClimb(this).getAutoClimbWithCutoffCommand(ClimbSide.LEFT, 16));
    addAuto(
        "Trench Climb Right with Timeout",
        new TrenchClimbMirrored(this).getAutoClimbWithCutoffCommand(ClimbSide.RIGHT, 16));
    // autoChooser.add(
    //         "Trnech Climb Left with Right Climb with Timeout",
    //         new TrenchClimb(this).getAutoClimbWithCutoffCommand(ClimbSide.RIGHT, 15));
    // autoChooser.add(
    //         "Trnech Climb Right with Left Climb with Timeout",
    //         new TrenchClimbMirrored(this).getAutoClimbWithCutoffCommand(ClimbSide.LEFT, 15));

    addAuto("InsideOut Aggro LEFT", new DoubleSwipeAgainstHub(this).getAutoCommand());
    addAuto(
        "InsideOut Aggro RIGHT", new DoubleSwipeAgainstHubMirrored(this).getAutoCommand());
    addAuto(
        "InsideOut Aggro RIGHT CLIMB 2 sec",
        new DoubleSwipeAgainstHubMirrored(this).getAutoClimbWithCutoffCommand(ClimbSide.RIGHT, 18));
    addAuto(
        "InsideOut Aggro RIGHT CLIMB AFTER",
        new DoubleSwipeAgainstHubMirrored(this).getAutoClimbAfterPathCommand(ClimbSide.RIGHT));
    addAuto(
        "InsideOut Aggro LEFT CLIMB 2 sec",
        new DoubleSwipeAgainstHubMirrored(this).getAutoClimbWithCutoffCommand(ClimbSide.LEFT, 18));
    addAuto(
        "InsideOut Aggro LEFT CLIMB AFTER",
        new DoubleSwipeAgainstHubMirrored(this).getAutoClimbAfterPathCommand(ClimbSide.LEFT));

    addAuto(
        "InsideOut Aggro Double LEFT", new DoubleSwipeDoubleAggro(this).getAutoCommand());
    addAuto(
        "InsideOut Aggro Double RIGHT", new DoubleSwipeDoubleAggroMirrored(this).getAutoCommand());

    // DEAD/TESTING AUTOS:

    // autoChooser.add("Over Bump Auto", new AutoExampleA(this).getAutoCommand());
    // autoChooser.add("Translational PID Tuning", new PIDTuningAuto(this).getAutoCommand());
    // autoChooser.add("Rotational PID Tuning", new
    // RotationalPIDTuning(this).getAutoCommand());
    // autoChooser.add("CrossTrack PID Tuning", new CrossPIDTuning(this).getAutoCommand());

    // autoChooser.add("Loop Auto RED", new LoopAutoRED(this).getAutoCommand());
    // autoChooser.add("Depot Loop", new depotLoop(this).getAutoCommand());
    // autoChooser.add("Depot Test", new depotTest(this).getAutoCommand());

  }

  private void addAuto(String name, Command command) {
    autoChooser.add(name, autonomousEvents.wrap(command));
  }

  /** Called after canceling the selected routine when leaving autonomous, including disable. */
  public void stopAutonomous() {
    autonomousEvents.stop();
  }

  private void stopAutoMechanisms() {
    shooterManager.setShooting(false);
    shooter.setIsPassing(false);
    shooter.stopShooter();
    feederManager.stopFeeder();
    hopperManager.setHopperState(HopperState.IDLE);
    hopper.hopperSTOPFunction();
    // Stop collection/agitation without deploying an intake that is already stowed.
    if (intakeManager.getIntakeState() != IntakeState.STOWED
        && intakeManager.getIntakeState() != IntakeState.STOWED_SLOWLY) {
      intakeManager.setIntakeState(IntakeState.DOWNSTOPPED);
    }
    intakeRoller.intakeSTOPFunction();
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

  public DriverXboxController getController() {
    return controller;
  }

  public void updateDriverController() {
    controller.updateLayout(controllerLayoutChooser.getSelected());
    controller.logInputs();
  }

  public StreamDeck getStreamDeck() {
    return streamdeck;
  }

  private IntakeRoller buildIntakeRoller() {

    boolean disabled = isDisabled(Subsystem.INTAKE_ROLLER);
    return new IntakeRoller(
        IntakeConstants.rollerMotorConfigs(), config -> IOFactory.rollerMotor(config, disabled));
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
    HoodSensorIO sensorIO =
        disabled || !RobotBase.isReal()
            ? new HoodSensorIODisabled()
            : new HoodSensorIOHardware(HoodConstants.kSensorSmartIoChannel);
    return new Hood(config, io, sensorIO);
  }

  private Shooter buildShooter() {
    FlywheelSubsystemConfig config = ShooterConstants.kShooterConfig;
    boolean disabled = isDisabled(Subsystem.SHOOTER);
    FlywheelIO io = IOFactory.flywheelLeaderMotor(config, disabled);
    FlywheelIO[] followerIOs =
        new FlywheelIO[] {
          IOFactory.flywheelFollowerMotor(config.followers[0], disabled, io),
          IOFactory.flywheelFollowerMotor(config.followers[1], disabled, io),
          IOFactory.flywheelFollowerMotor(config.followers[2], disabled, io),
        };
    return new Shooter(config, io, followerIOs);
  }

  private Feeder buildFeeder() {
    FlywheelSubsystemConfig config = FeederConstants.kFeederConfig;
    boolean disabled = isDisabled(Subsystem.FEEDER);
    FlywheelIO io = IOFactory.flywheelLeaderMotor(config, disabled);
    // Left feeder follows the right feeder.
    FlywheelIO[] followerIOs =
        new FlywheelIO[] {IOFactory.flywheelFollowerMotor(config.followers[0], disabled, io)};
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
      aprilTagIOs =
          Arrays.stream(cams.aprilTagCameras())
              .map(c -> (VisionIOAprilTag) new VisionIOAprilTagSim(c.name(), c.transform()))
              .toArray(VisionIOAprilTag[]::new);
    } else {
      aprilTagIOs =
          Arrays.stream(cams.aprilTagCameras())
              .map(c -> (VisionIOAprilTag) new VisionIOAprilTagHardware(c.name(), c.transform()))
              .toArray(VisionIOAprilTag[]::new);
    }

    VisionIOObjDetection fieldIO;
    VisionIOObjDetection hopperIO;

    if (isDisabled(Subsystem.VISION_OBJECTDETECTION)) {
      fieldIO = new VisionIOObjDetectionDisabled();
    } else {
      fieldIO =
          cams.fieldObjDetectionCamera()
              .map(
                  c ->
                      RobotBase.isSimulation()
                          ? (VisionIOObjDetection)
                              new VisionIOObjDetectionSim(c.name(), c.transform(), robotState, true)
                          : (VisionIOObjDetection)
                              new VisionIOObjDetectionHardware(
                                  c.name(), c.transform(), robotState, true))
              .orElse(new VisionIOObjDetectionDisabled());

      hopperIO =
          cams.hopperObjDetectionCamera()
              .map(
                  c ->
                      RobotBase.isSimulation()
                          ? (VisionIOObjDetection)
                              new VisionIOObjDetectionSim(
                                  c.name(), c.transform(), robotState, false)
                          : (VisionIOObjDetection)
                              new VisionIOObjDetectionHardware(
                                  c.name(), c.transform(), robotState, false))
              .orElse(new VisionIOObjDetectionDisabled());
    }
    if (isDisabled(Subsystem.VISION_HOPPERDETECTION)) {
      hopperIO = new VisionIOObjDetectionDisabled();
    } else {
      hopperIO =
          cams.hopperObjDetectionCamera()
              .map(
                  c ->
                      RobotBase.isSimulation()
                          ? (VisionIOObjDetection)
                              new VisionIOObjDetectionSim(
                                  c.name(), c.transform(), robotState, false)
                          : (VisionIOObjDetection)
                              new VisionIOObjDetectionHardware(
                                  c.name(), c.transform(), robotState, false))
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
