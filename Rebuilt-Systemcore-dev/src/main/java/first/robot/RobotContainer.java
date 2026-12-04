// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import java.util.Arrays;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.WaitCommand;
import org.wpilib.command2.button.Trigger;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import first.config.ConfigConstants;
import first.config.RobotConfig.Subsystem;
import first.lib.subsystems.config.GenericSubsystemConfig;
import first.lib.util.controls.streamdeck.StreamDeck;
import first.robot.autos.AutonomousEvents;
import first.robot.autos.DoubleSwipeAgainstHub;
import first.robot.autos.DoubleSwipeAgainstHubMirrored;
import first.robot.autos.DoubleSwipeCenter;
import first.robot.autos.DoubleSwipeCenterMirrored;
import first.robot.autos.DoubleSwipeCross;
import first.robot.autos.DoubleSwipeCrossMirrored;
import first.robot.autos.DoubleSwipeDoubleAggro;
import first.robot.autos.DoubleSwipeDoubleAggroMirrored;
import first.robot.autos.DoubleSwipeFar;
import first.robot.autos.DoubleSwipeMirrored;
import first.robot.autos.DoubleSwipeNear;
import first.robot.autos.DoubleSwipeNearMirrored;
import first.robot.autos.DoubleTrench;
import first.robot.autos.DoubleTrenchAggressive;
import first.robot.autos.DoubleTrenchAggressiveMirrored;
import first.robot.autos.DoubleTrenchMirrored;
import first.robot.autos.OnlyTrench;
import first.robot.autos.OnlyTrenchMirrored;
import first.robot.autos.TrenchBumpBump;
import first.robot.autos.TrenchBumpBumpMirrored;
import first.robot.autos.TrenchClimb;
import first.robot.autos.TrenchClimbMirrored;
import first.robot.autos.TrenchInsideOut;
import first.robot.autos.TrenchInsideOutMirrored;
import first.robot.autos.TrenchSwipeHub;
import first.robot.autos.TrenchSwipeHubMirrored;
import first.robot.autos.TripleTrench;
import first.robot.autos.TripleTrenchMirrored;
import first.robot.humancontrols.DriverControls;
import first.robot.humancontrols.DriverXboxController;
import first.robot.humancontrols.ElasticTabs;
import first.robot.humancontrols.StreamdeckControls;
import first.robot.subsystems.box.Box;
import first.robot.subsystems.box.BoxConstants;
import first.robot.subsystems.box.BoxManager;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.subsystems.drive.DriveConstants.ClimbSide;
import first.robot.subsystems.drive.IO.DriveIODisabled;
import first.robot.subsystems.drive.IO.DriveIOHardware;
import first.robot.subsystems.drive.IO.DriveIOSim;
import first.robot.subsystems.feeder.Feeder;
import first.robot.subsystems.feeder.FeederConstants;
import first.robot.subsystems.feeder.FeederManager;
import first.robot.subsystems.feeder.FeederConstants.FeederState;
import first.robot.subsystems.hopper.Hopper;
import first.robot.subsystems.hopper.HopperConstants;
import first.robot.subsystems.hopper.HopperManager;
import first.robot.subsystems.hopper.HopperConstants.HopperState;
import first.robot.subsystems.intake.IntakeConstants;
import first.robot.subsystems.intake.IntakeManager;
import first.robot.subsystems.intake.IntakePivot;
import first.robot.subsystems.intake.IntakeRoller;
import first.robot.subsystems.intake.IntakeConstants.IntakeState;
import first.robot.subsystems.led.Led;
import first.robot.subsystems.led.LedIODisabled;
import first.robot.subsystems.led.LedIOStandard;
import first.robot.subsystems.shooter.Hood;
import first.robot.subsystems.shooter.HoodConstants;
import first.robot.subsystems.shooter.HoodSensorIO;
import first.robot.subsystems.shooter.HoodSensorIODisabled;
import first.robot.subsystems.shooter.HoodSensorIOHardware;
import first.robot.subsystems.shooter.Shooter;
import first.robot.subsystems.shooter.ShooterConstants;
import first.robot.subsystems.shooter.ShooterManager;
import first.robot.subsystems.shooter.ShooterConstants.ShooterState;
import first.robot.subsystems.vision.Vision;
import first.robot.subsystems.vision.VisionConstants;
import first.robot.subsystems.vision.VisionIOAprilTag;
import first.robot.subsystems.vision.VisionIOObjDetection;
import first.robot.subsystems.vision.IOAprilTag.VisionIOAprilTagDisabled;
import first.robot.subsystems.vision.IOAprilTag.VisionIOAprilTagHardware;
import first.robot.subsystems.vision.IOAprilTag.VisionIOAprilTagSim;
import first.robot.subsystems.vision.IOObjDetection.VisionIOObjDetectionDisabled;
import first.robot.subsystems.vision.IOObjDetection.VisionIOObjDetectionHardware;
import first.robot.subsystems.vision.IOObjDetection.VisionIOObjDetectionSim;
import first.robot.viz.RobotVisualization;

public class RobotContainer {

  private final IntakeRoller intakeRoller;
  private final IntakePivot intakePivot;
  private final IntakeManager intakeManager;

  private final Box box;
  private final BoxManager boxManager;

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

  private final AutonomousEvents autonomousEvents;

  // Match the DS application sending the packets, regardless of the controller's USB host OS.
  private final DriverXboxController controller = new DriverXboxController(0, DriverXboxController.Layout.FIRST_DS);
  private final LoggedNetworkChooser<DriverXboxController.Layout> controllerLayoutChooser = new LoggedNetworkChooser<>(
      "/SmartDashboard/Driver Controller Layout");
  private final StreamDeck streamdeck = new StreamDeck();
  private final LoggedNetworkChooser<Command> autoChooser = new LoggedNetworkChooser<>("/SmartDashboard/Auto Chooser");

  public RobotContainer() {
    controllerLayoutChooser.addDefault("FIRST DS", DriverXboxController.Layout.FIRST_DS);
    controllerLayoutChooser.add("NI DS", DriverXboxController.Layout.NI_DS);

    robotState = new RobotState();

    intakeRoller = new IntakeRoller(this, IntakeConstants.INTAKE_ROLLER_CONFIG, isDisabled(Subsystem.INTAKE_ROLLER));
    intakePivot = new IntakePivot(this, IntakeConstants.INTAKE_PIVOT_CONFIG, isDisabled(Subsystem.INTAKE_PIVOT));
    box = new Box(this, BoxConstants.BOX_CONFIG, isDisabled(Subsystem.BOX));
    hopper = new Hopper(this, HopperConstants.HOPPER_CONFIG, isDisabled(Subsystem.HOPPER));
    hood = buildHood();
    shooter = new Shooter(this, ShooterConstants.SHOOTER_CONFIG, isDisabled(Subsystem.SHOOTER));
    feeder = new Feeder(this, FeederConstants.FEEDER_CONFIG, isDisabled(Subsystem.FEEDER));
    drive = buildDrive();
    vision = buildVision(drive);
    if (isDisabled(Subsystem.VISION_APRILTAG) && isDisabled(Subsystem.VISION_OBJECTDETECTION))
      vision.setUseVision(false);
    led = buildLed();

    intakeManager = new IntakeManager(this);
    hopperManager = new HopperManager(this);
    shooterManager = new ShooterManager(this, robotState);
    feederManager = new FeederManager(this);
    boxManager = new BoxManager(this);

    new Trigger(() -> shooterManager.isShooting() || shooterManager.isPassing())
        .onFalse(shooterManager.endShootingCycle());

    autonomousEvents = new AutonomousEvents(this::stopAutoMechanisms);
    registerAutonomousEvents();
    visualization = new RobotVisualization(this);
    configureDefaults();
    configureBindings();
    configureAutoChooser();
    setInitialPosition();
  }

  private void registerAutonomousEvents() {
    autonomousEvents.register("BoxClimb", boxManager.setClimb());
    autonomousEvents.register("intakeOn", intakeManager.intake());
    autonomousEvents.register("intakeOff", intakeManager.downstop());
    autonomousEvents.register("boxExtend", boxManager.setExtend());
    autonomousEvents.register("boxStow", boxManager.setPushingStow());
    autonomousEvents.register("feederReverse", Commands.sequence(feederManager.revFeederShoot(),
        Commands.waitSeconds(FeederConstants.REVERSE_TIME_SECONDS + 1), feederManager.stopFeederShoot()));
    autonomousEvents.register("feederStop", feederManager.stopFeederShoot());
    autonomousEvents.register("shooterStop", shooterManager.stopShooting());
    autonomousEvents.register("autoShoot",
        Commands
            .parallel(shooterManager.startShooting(), feederManager.startFeederShoot(),
                Commands.sequence(
                    Commands.waitUntil(
                        () -> (shooter.isAtSetpoint() && feeder.isAtSetpoint() && drive.isAutoAlignAtSetpoint())),
                    intakeManager.pushUp()),
                Commands
                    .sequence(
                        Commands.waitUntil(
                            () -> (shooter.isAtSetpoint() && feeder.isAtSetpoint() && (drive.isAutoAlignAtSetpoint()))),
                        Commands.parallel(hopperManager.runHopper()).until(
                            () -> !shooter.isAtSetpoint() || !feeder.isAtSetpoint() || !drive.isAutoAlignAtSetpoint()))
                    .repeatedly())
            .onlyWhile(shooterManager::isShooting)
            .beforeStarting(Commands.sequence(hopperManager.reverseHopper(),
                new WaitCommand(HopperConstants.HOPPER_REVERSE_TIME_SECONDS), hopperManager.stopHopper()))
            .finallyDo(this::stopAutoMechanisms));

    autonomousEvents.register("autoShootWithWait",
        Commands.parallel(shooterManager.startShooting(), feederManager.startFeederShoot(),
            Commands.sequence(
                Commands.waitUntil(
                    () -> (shooter.isAtSetpoint() && feeder.isAtSetpoint() && drive.isAutoAlignAtSetpoint())),
                Commands.parallel(intakeManager.pushUp(), Commands.waitSeconds(4).finallyDo(() -> {
                  RobotState.isDoneShooting = true;
                }))),
            Commands
                .sequence(
                    Commands.waitUntil(
                        () -> (shooter.isAtSetpoint() && feeder.isAtSetpoint() && (drive.isAutoAlignAtSetpoint()))),
                    Commands.parallel(hopperManager.runHopper()).until(
                        () -> !shooter.isAtSetpoint() || !feeder.isAtSetpoint() || !drive.isAutoAlignAtSetpoint()))
                .repeatedly())
            .onlyWhile(shooterManager::isShooting)
            .beforeStarting(Commands.sequence(hopperManager.reverseHopper(),
                new WaitCommand(HopperConstants.HOPPER_REVERSE_TIME_SECONDS), hopperManager.stopHopper()))
            .finallyDo(this::stopAutoMechanisms));
  }

  private void configureDefaults() {
    drive.setDefaultCommand(drive.joystickDrive(() -> -controller.getLeftY(), () -> -controller.getLeftX(),
        () -> -controller.getRightX(), () -> -controller.getRightY(), this));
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
    System.out.println("[STARTUP] Driver controls initialized.");
    new StreamdeckControls(this);
    System.out.println("[STARTUP] StreamDeck controls initialized.");
    if (ConfigConstants.elasticButtonsEnabled) {
      new ElasticTabs(this, robotState);
      System.out.println("[STARTUP] Elastic dashboard initialized.");
    } else {
      System.out.println("[STARTUP] Elastic dashboard skipped (disabled).");
    }
  }

  private void setInitialPosition() {
    if (RobotBase.isSimulation()) {
      drive.resetOdometry(new Pose2d(4, 5.5, new Rotation2d()));
    }
  }

  private void configureAutoChooser() {
    autoChooser.addDefault("Do Nothing", autonomousEvents.wrap(Commands.none()));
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
    addAuto("Trench Trench Trench Near Right", new TrenchInsideOutMirrored(this).getAutoCommand());
    addAuto("Only Trench Left", new OnlyTrench(this).getAutoCommand());
    addAuto("Only Trench Right", new OnlyTrenchMirrored(this).getAutoCommand());
    addAuto("Trench Bump Bump Left", new TrenchBumpBump(this).getAutoCommand());
    addAuto("Trench Bump Bump Right", new TrenchBumpBumpMirrored(this).getAutoCommand());
    addAuto("Trench Climb Left", new TrenchClimb(this).getAutoCommand());
    addAuto("Trench Climb Right", new TrenchClimbMirrored(this).getAutoCommand());
    addAuto("Trench Climb Left with Timeout", new TrenchClimb(this).getAutoClimbWithCutoffCommand(ClimbSide.LEFT, 16));
    addAuto("Trench Climb Right with Timeout",
        new TrenchClimbMirrored(this).getAutoClimbWithCutoffCommand(ClimbSide.RIGHT, 16));
    // autoChooser.add(
    // "Trnech Climb Left with Right Climb with Timeout",
    // new TrenchClimb(this).getAutoClimbWithCutoffCommand(ClimbSide.RIGHT, 15));
    // autoChooser.add(
    // "Trnech Climb Right with Left Climb with Timeout",
    // new TrenchClimbMirrored(this).getAutoClimbWithCutoffCommand(ClimbSide.LEFT, 15));
    addAuto("InsideOut Aggro LEFT", new DoubleSwipeAgainstHub(this).getAutoCommand());
    addAuto("InsideOut Aggro RIGHT", new DoubleSwipeAgainstHubMirrored(this).getAutoCommand());
    addAuto("InsideOut Aggro RIGHT CLIMB 2 sec",
        new DoubleSwipeAgainstHubMirrored(this).getAutoClimbWithCutoffCommand(ClimbSide.RIGHT, 18));
    addAuto("InsideOut Aggro RIGHT CLIMB AFTER",
        new DoubleSwipeAgainstHubMirrored(this).getAutoClimbAfterPathCommand(ClimbSide.RIGHT));
    addAuto("InsideOut Aggro LEFT CLIMB 2 sec",
        new DoubleSwipeAgainstHubMirrored(this).getAutoClimbWithCutoffCommand(ClimbSide.LEFT, 18));
    addAuto("InsideOut Aggro LEFT CLIMB AFTER",
        new DoubleSwipeAgainstHubMirrored(this).getAutoClimbAfterPathCommand(ClimbSide.LEFT));
    addAuto("InsideOut Aggro Double LEFT", new DoubleSwipeDoubleAggro(this).getAutoCommand());
    addAuto("InsideOut Aggro Double RIGHT", new DoubleSwipeDoubleAggroMirrored(this).getAutoCommand());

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
    shooterManager.setState(ShooterState.IDLE);
    feederManager.setState(FeederState.IDLE);
    hopperManager.setState(HopperState.IDLE);
    if (intakeManager.getState() != IntakeState.STOWED) {
      intakeManager.setState(IntakeState.DOWNSTOPPED);
    }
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

  public BoxManager getBoxManager() {
    return boxManager;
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

  private Hood buildHood() {
    GenericSubsystemConfig config = HoodConstants.HOOD_CONFIG;
    HoodSensorIO sensorIO = isDisabled(Subsystem.HOOD) || !RobotBase.isReal()
        ? new HoodSensorIODisabled()
        : new HoodSensorIOHardware(HoodConstants.SENSOR_SMART_IO_CHANNEL);
    return new Hood(this, config, isDisabled(Subsystem.HOOD), sensorIO);
  }

  private Drive buildDrive() {
    if (isDisabled(Subsystem.DRIVE)) {
      return new Drive(robotState, new DriveIODisabled());
    }
    if (RobotBase.isSimulation()) {
      return new Drive(robotState, new DriveIOSim(robotState, DriveConstants.DRIVETRAIN.getDriveTrainConstants(),
          DriveConstants.DRIVETRAIN.getModuleConstants()));
    }
    return new Drive(robotState, new DriveIOHardware(robotState, DriveConstants.DRIVETRAIN.getDriveTrainConstants(),
        DriveConstants.DRIVETRAIN.getModuleConstants()));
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
              ? (VisionIOObjDetection) new VisionIOObjDetectionSim(c.name(), c.transform(), robotState, true)
              : (VisionIOObjDetection) new VisionIOObjDetectionHardware(c.name(), c.transform(), robotState, true))
          .orElse(new VisionIOObjDetectionDisabled());

      hopperIO = cams.hopperObjDetectionCamera()
          .map(c -> RobotBase.isSimulation()
              ? (VisionIOObjDetection) new VisionIOObjDetectionSim(c.name(), c.transform(), robotState, false)
              : (VisionIOObjDetection) new VisionIOObjDetectionHardware(c.name(), c.transform(), robotState, false))
          .orElse(new VisionIOObjDetectionDisabled());
    }
    if (isDisabled(Subsystem.VISION_HOPPERDETECTION)) {
      hopperIO = new VisionIOObjDetectionDisabled();
    } else {
      hopperIO = cams.hopperObjDetectionCamera()
          .map(c -> RobotBase.isSimulation()
              ? (VisionIOObjDetection) new VisionIOObjDetectionSim(c.name(), c.transform(), robotState, false)
              : (VisionIOObjDetection) new VisionIOObjDetectionHardware(c.name(), c.transform(), robotState, false))
          .orElse(new VisionIOObjDetectionDisabled());
    }

    return new Vision(robotState, drive, aprilTagIOs, fieldIO, hopperIO);
  }

  private Led buildLed() {
    if (isDisabled(Subsystem.LED)) {
      return new Led(new LedIODisabled());
    }
    return new Led(new LedIOStandard() {});
  }
}
