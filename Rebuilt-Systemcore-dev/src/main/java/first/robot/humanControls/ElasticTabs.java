package first.robot.humancontrols;

import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;

import first.lib.util.COColor;
import first.lib.util.controls.elasticbutton.ElasticDashboard;
import first.lib.util.controls.elasticbutton.ElasticTab;
import first.robot.RobotContainer;
import first.robot.RobotState;
import first.robot.commands.DriveToFuelCommand;
import first.robot.commands.ShooterTuningCommand;
import first.robot.subsystems.box.Box;
import first.robot.subsystems.box.BoxManager;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.subsystems.drive.DriveConstants.ClimbSide;
import first.robot.subsystems.feeder.Feeder;
import first.robot.subsystems.feeder.FeederManager;
import first.robot.subsystems.hopper.Hopper;
import first.robot.subsystems.hopper.HopperManager;
import first.robot.subsystems.intake.IntakeManager;
import first.robot.subsystems.intake.IntakePivot;
import first.robot.subsystems.intake.IntakeRoller;
import first.robot.subsystems.led.Led;
import first.robot.subsystems.led.LedConstants.LedStrip;
import first.robot.subsystems.shooter.Hood;
import first.robot.subsystems.shooter.HoodConstants;
import first.robot.subsystems.shooter.Shooter;
import first.robot.subsystems.shooter.ShooterManager;
import first.robot.subsystems.vision.VisionConstants;

import org.wpilib.command2.Commands;

public class ElasticTabs {
  private final RobotContainer container;
  private final Drive drive;

  private final IntakePivot intakePivot;
  private final IntakeRoller intakeRoller;
  private final IntakeManager intakeManager;

  private final Hood hood;
  private final Shooter shooter;
  private final ShooterManager shooterManager;

  private final Feeder feeder;
  private final FeederManager feederManager;

  private final Box box;
  private final BoxManager boxManager;

  private final Hopper hopper;
  private final HopperManager hopperManager;

  private final Led led;

  private final ElasticDashboard dashboard = new ElasticDashboard();

  public ElasticTabs(RobotContainer container, RobotState robotState) {
    this.container = container;
    drive = container.getDrive();

    intakePivot = container.getIntakePivot();
    intakeRoller = container.getIntakeRoller();
    intakeManager = container.getIntakeManager();

    box = container.getBox();
    boxManager = container.getBoxManager();

    hood = container.getHood();
    shooter = container.getShooter();
    shooterManager = container.getShooterManager();

    feeder = container.getFeeder();
    feederManager = container.getFeederManager();

    hopper = container.getHopper();
    hopperManager = container.getHopperManager();

    led = container.getLed();
    buildElasticTabs();
  }

  private void buildElasticTabs() {
    // Only build tabs for enabled subsystems
    if (intakeManager.isEnabled()) {
      buildIntakeTab();
    }
    if (hopperManager.isEnabled()) {
      buildHopperTab();
    }
    if (shooterManager.isEnabled()) {
      buildShooterTab();
    }
    if (feederManager.isEnabled()) {
      buildFeederTab();
    }
    if (box.isEnabled()) {
      buildBoxTab();
    }
    buildDriveTab(); // Drive is always enabled
    buildLedTab(); // LED is always enabled
    buildTestTab();
  }

  private void buildIntakeTab() {
    String key = "Intake";
    ElasticTab tab = dashboard.addTab(key, container.getIntakeRoller(), container.getIntakePivot());

    // Configure the while-held behavior
    tab.addHoldButton("Roller Forward (While Held)").whileTrue(intakeRoller.forward()).onFalse(intakeRoller.stop());
    tab.addHoldButton("Roller Reverse (While Held)").whileTrue(intakeRoller.reverse()).onFalse(intakeRoller.stop());

    tab.addHoldButton("Pivot Voltage Up (While Held)").whileTrue(intakePivot.upVoltage()).onFalse(intakePivot.stop());
    tab.addHoldButton("Pivot Voltage Down (While Held)").whileTrue(intakePivot.downVoltage())
        .onFalse(intakePivot.stop());
    tab.addPressButton("Pivot Stow (When Pressed)").onTrue(intakePivot.stow());
    tab.addPressButton("Pivot Deployed Position (When Pressed)").onTrue(intakePivot.deploy());
    tab.addPressButton("Pivot Position Command (When Pressed)").onTrue(intakePivot.manualPosition());

    tab.addPressButton("STOW (When Pressed)").onTrue(intakeManager.stow());
    tab.addPressButton("INTAKE (When Pressed)").onTrue(intakeManager.intake());
    tab.addPressButton("DEPLOY (When Pressed)").onTrue(intakeManager.intake());

    tab.addPressButton("Print Intake Absolute Rotations")
        .onTrue(intakePivot.printAbsoluteRotations().ignoringDisable(true));
  }

  private void buildHopperTab() {
    String key = "Hopper";
    ElasticTab tab = dashboard.addTab(key, container.getHopper());

    tab.addHoldButton("Hopper Voltage FWD (While Held)").whileTrue(hopper.forward()).onFalse(hopper.stop());
    tab.addHoldButton("Hopper Voltage REV (While Held)").whileTrue(hopper.reverse()).onFalse(hopper.stop());
  }

  private void buildShooterTab() {
    String key = "Shooter";
    ElasticTab tab = dashboard.addTab(key, container.getHood(), container.getShooter());

    tab.addHoldButton("Hood Voltage UP Command (While Held)").whileTrue(hood.upVoltage())
        .onFalse(hood.hoodVoltageSTOP());
    tab.addHoldButton("Hood Voltage DOWN Command (While Held)").whileTrue(hood.downVoltage())
        .onFalse(hood.hoodVoltageSTOP());
    tab.addPressButton("Hood Max Up (When Pressed)")
        .onTrue(hood.positionSetpointCommand(() -> HoodConstants.FORWARD_LIMIT_RADS));
    tab.addPressButton("Hood Max Down (When Pressed)")
        .onTrue(hood.positionSetpointCommand(() -> HoodConstants.STOWED_ANGLE_RADIANS));
    tab.addPressButton("Move Hood Position (When Pressed)").onTrue(hood.manualPosition());
    tab.addPressButton("Set Current Hood Position as Zero (WhenPressed)")
        .onTrue(hood.setHoodZeroCommand().ignoringDisable(true));
    tab.addPressButton("Hood Zero Command (When Pressed)").onTrue(hood.zeroHoodCommand());

    tab.addPressButton("Set Hood To Zero")
        .onTrue(Commands.runOnce(() -> hood.setCurrentPosition(HoodConstants.REVERSE_LIMIT_RADS)));

    tab.addHoldButton("Set Shooter Torque FOC Velocity (While Held)").whileTrue(shooter.shooterON());

    tab.addHoldButton("LUT Tuning (While Held)")
        .whileTrue(new ShooterTuningCommand(shooter, hood, shooterManager, feederManager, hopperManager, feeder));
  }

  private void buildFeederTab() {
    String key = "Feeder";
    ElasticTab tab = dashboard.addTab(key, container.getFeeder());

    tab.addHoldButton("Feeder Up Velocity torque (While Held)").whileTrue(feeder.forward()).onFalse(feeder.stop());
    tab.addHoldButton("Feeder Down Velocity torque (While Held)").whileTrue(feeder.reverse()).onFalse(feeder.stop());
    tab.addHoldButton("Feeder Up Voltage (While Held)").whileTrue(feeder.forwardVoltage()).onFalse(feeder.stop());
    tab.addHoldButton("Feeder Down Voltage (While Held)").whileTrue(feeder.reverseVoltage()).onFalse(feeder.stop());
  }

  private void buildBoxTab() {
    String key = "Box";
    ElasticTab tab = dashboard.addTab(key, container.getBox());

    tab.addPressButton("Box Extend Command (While Held)").onTrue(boxManager.setExtend());
    tab.addPressButton("Box Stow Command (While Held)").onTrue(boxManager.setPushingStow());
    tab.addPressButton("Box Climb Command (When Pressed)").onTrue(boxManager.setClimb());
    tab.addPressButton("Box Zero Command (When Pressed)").onTrue(boxManager.zeroBoxCommand());
    tab.addPressButton("Set Current Box Position To Zero (When Pressed)")
        .onTrue(Commands.runOnce(() -> box.setCurrentPosition(0.0)));
    tab.addHoldButton("Box Voltage UP Command (While Held)").whileTrue(box.upVoltage());
    tab.addHoldButton("Box Voltage DOWN Command (While Held)").whileTrue(box.downVoltage());
  }

  private void buildDriveTab() {
    String key = "Drive";
    ElasticTab tab = dashboard.addTab(key);
    SwerveRequest.FieldCentric fieldCentricReq = new SwerveRequest.FieldCentric()
        .withDriveRequestType(SwerveModule.DriveRequestType.Velocity);
    // tab.addHoldButton("Characterize
    // Feedforward").whileTrue(DriveCommands.feedforwardCharacterization(drive));
    // tab.addHoldButton("Characterize Slip Current").whileTrue(
    // Commands.print("running slip current test")
    // .andThen(DriveCommands.slipCurrentCharacterization(drive)));
    // tab.addHoldButton("Characterize Wheel Radius")
    // .whileTrue(DriveCommands.wheelRadiusCharacterization(drive));
    // tab.addPressButton("Drive Stop X").onTrue(
    // Commands.runOnce(
    // drive.setControl(
    // fieldCentricReq
    // .withVelocityX(0)
    // )
    // )

    // );
    tab.addHoldButton("Drive Forward Half Speed (While Held)")
        .whileTrue(Commands.run(() -> drive.setControl(
            fieldCentricReq.withVelocityX(0.5 * DriveConstants.DRIVE_MAX_SPEED).withVelocityY(0).withRotationalRate(0)),
            drive))
        .onFalse(Commands.run(
            () -> drive.setControl(fieldCentricReq.withVelocityX(0).withVelocityY(0).withRotationalRate(0)), drive));

    tab.addHoldButton("Drive Turn Clockwise (While Held)")
        .whileTrue(Commands.run(() -> drive.setControl(fieldCentricReq.withVelocityX(0).withVelocityY(0)
            .withRotationalRate(0.5 * DriveConstants.DRIVE_MAX_ANGULAR_RATE)), drive))
        .onFalse(Commands.run(
            () -> drive.setControl(fieldCentricReq.withVelocityX(0).withVelocityY(0).withRotationalRate(0)), drive));

    tab.addHoldButton("Drive Robot Relative")
        .whileTrue(drive.joystickDriveRobotRelative(() -> -container.getController().getLeftY(),
            () -> -container.getController().getLeftX(), () -> -container.getController().getRightX()));

    tab.addPressButton("Reset Pose To Vision").onTrue(Commands.runOnce(() -> {
      var visionPose = RobotState.getVisionPose(VisionConstants.visionPoseThresholdSeconds);
      if (visionPose.isPresent()) {
        drive.resetOdometry(visionPose.get());
      }
    }, drive));

    tab.addHoldButton("Test Drive To Pose").whileTrue(new DriveToFuelCommand(container));
    tab.addPressButton("Toggle rotate in movement direction").onTrue(Commands.runOnce(() -> {
      drive.toggleRotateHeading();
    }));
    tab.addHoldButton("Left Climb").whileTrue(boxManager.setExtend().andThen(drive.autoClimb(ClimbSide.LEFT)));
    tab.addHoldButton("Right Climb").whileTrue(boxManager.setExtend().andThen(drive.autoClimb(ClimbSide.RIGHT)));
  }

  private void buildLedTab() {
    String key = "Led";
    ElasticTab tab = dashboard.addTab(key);

    tab.addPressButton("Solid Red").onTrue(led.commandSolidColor(COColor.RED).ignoringDisable(true));
    tab.addPressButton("Right Red").onTrue(led.commandSolidColor(COColor.RED, LedStrip.RIGHT).ignoringDisable(true));
    tab.addPressButton("Left Yellow")
        .onTrue(led.commandSolidColor(COColor.YELLOW, LedStrip.LEFT).ignoringDisable(true));
    tab.addPressButton("Right Red Left Yellow").onTrue(led.commandSolidColor(COColor.RED, LedStrip.RIGHT)
        .andThen(led.commandSolidColor(COColor.YELLOW, LedStrip.LEFT)).ignoringDisable(true));
    tab.addPressButton("Solid Orange").onTrue(led.commandSetOrange().ignoringDisable(true));
    tab.addPressButton("Solid Teal").onTrue(led.commandSetTeal().ignoringDisable(true));
    tab.addPressButton("Blink Red").onTrue(led.commandBlinkingState(COColor.RED, 0.5).ignoringDisable(true));
    tab.addPressButton("Fire").onTrue(led.commandFire().ignoringDisable(true));
    tab.addPressButton("Rainbow").onTrue(led.commandRainbow().ignoringDisable(true));
    tab.addPressButton("ColorflowCO").onTrue(led.commandColorflowCO().ignoringDisable(true));
    tab.addPressButton("Off").onTrue(led.commandOff().ignoringDisable(true));
    tab.addPressButton("Half Orange")
        .onTrue(led.commandPercentageFull(() -> 0.5, COColor.CO_ORANGE_LED).ignoringDisable(true));
    tab.addPressButton("Partial Orange")
        .onTrue(led.commandSolidColorNumLeds(COColor.CO_ORANGE_LED, led::getLedsOn).ignoringDisable(true));
    tab.addPressButton("Larson Blue").onTrue(led.commandLarson(COColor.BLUE).ignoringDisable(true));
    tab.addPressButton("Larson Red").onTrue(led.commandLarson(COColor.RED).ignoringDisable(true));
    tab.addPressButton("Twinkle Off Blue").onTrue(led.commandTwinkle(COColor.BLUE, true).ignoringDisable(true));
    tab.addPressButton("Twinkle Off Red").onTrue(led.commandTwinkle(COColor.RED, true).ignoringDisable(true));
    tab.addPressButton("Twinkle Blue").onTrue(led.commandTwinkle(COColor.BLUE, false).ignoringDisable(true));
    tab.addPressButton("Twinkle Red").onTrue(led.commandTwinkle(COColor.RED, false).ignoringDisable(true));
  }

  private void buildTestTab() {
    String key = "Test";
    ElasticTab tab = dashboard.addTab(key);

    tab.addPressButton("Set Box and Hood to Coast (When Pressed)")
        .onTrue(hood.setCoast().alongWith(box.setCoast()).ignoringDisable(true));
    tab.addPressButton("Generate Json").onTrue(dashboard.generateDashboardJsonCommand());
  }
}
