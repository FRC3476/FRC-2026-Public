package first.robot.humancontrols;

import org.wpilib.command2.Commands;
import org.wpilib.command2.WaitCommand;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import first.lib.util.COColor;
import first.lib.util.controls.streamdeck.StreamDeck;
import first.lib.util.controls.streamdeck.StreamDeckButton;
import first.lib.util.controls.streamdeck.StreamDeckButtonConfig;
import first.robot.HubStateTracker;
import first.robot.RobotContainer;
import first.robot.RobotState;
import first.robot.HubStateTracker.AutoResult;
import first.robot.subsystems.box.BoxManager;
import first.robot.subsystems.box.BoxConstants.BoxState;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.DriveConstants.ClimbSide;
import first.robot.subsystems.feeder.FeederConstants;
import first.robot.subsystems.feeder.FeederManager;
import first.robot.subsystems.feeder.FeederConstants.FeederState;
import first.robot.subsystems.hopper.Hopper;
import first.robot.subsystems.hopper.HopperManager;
import first.robot.subsystems.hopper.HopperConstants.HopperState;
import first.robot.subsystems.intake.IntakeManager;
import first.robot.subsystems.intake.IntakePivot;
import first.robot.subsystems.intake.IntakeRoller;
import first.robot.subsystems.intake.IntakeConstants.IntakeState;
import first.robot.subsystems.shooter.Hood;
import first.robot.subsystems.shooter.ShooterManager;
import first.robot.subsystems.shooter.ShooterConstants.ShooterOverride;
import first.robot.subsystems.vision.VisionConstants;

public class StreamdeckControls {

  private final StreamDeck streamdeck;
  private final ShooterManager shooterManager;
  private final FeederManager feederManager;
  private final Drive drive;
  private final HopperManager hopperManager;
  private final IntakeManager intakeManager;
  private final Hopper hopper;
  private final IntakePivot intakePivot;
  private final IntakeRoller intakeRoller;
  private final Hood hood;
  private final BoxManager boxManager;

  public StreamdeckControls(RobotContainer container) {
    streamdeck = container.getStreamDeck();
    shooterManager = container.getShooterManager();
    feederManager = container.getFeederManager();
    drive = container.getDrive();
    hopperManager = container.getHopperManager();
    intakeManager = container.getIntakeManager();
    hopper = container.getHopper();
    intakePivot = container.getIntakePivot();
    intakeRoller = container.getIntakeRoller();
    hood = container.getHood();
    boxManager = container.getBoxManager();
    configureStreamdeckBindings();
  }

  private void configureStreamdeckBindings() {
    @SuppressWarnings("unused")
    StreamDeckButtonConfig orangeConfig = new StreamDeckButtonConfig(COColor.CO_ORANGE_PURE.toString(),
        COColor.BLACK.toString(), "");
    @SuppressWarnings("unused")
    StreamDeckButtonConfig blackConfig = new StreamDeckButtonConfig(COColor.BLACK.toString(), COColor.WHITE.toString(),
        "");
    @SuppressWarnings("unused")
    StreamDeckButtonConfig tealConfig = new StreamDeckButtonConfig(COColor.CO_TEAL_PURE.toString(),
        COColor.WHITE.toString(), "");
    @SuppressWarnings("unused")
    StreamDeckButtonConfig tealOnWhiteConfig = new StreamDeckButtonConfig(COColor.WHITE.toString(),
        COColor.CO_TEAL_PURE.toString(), "");
    @SuppressWarnings("unused")
    StreamDeckButtonConfig orangeOnWhiteConfig = new StreamDeckButtonConfig(COColor.WHITE.toString(),
        COColor.CO_ORANGE_PURE.toString(), "");
    @SuppressWarnings("unused")
    StreamDeckButtonConfig redConfig = new StreamDeckButtonConfig(COColor.RED.toString(), COColor.BLACK.toString(), "");
    @SuppressWarnings("unused")
    StreamDeckButtonConfig blueConfig = new StreamDeckButtonConfig(COColor.BLUE.toString(), COColor.WHITE.toString(),
        "");
    @SuppressWarnings("unused")
    StreamDeckButtonConfig yellowConfig = new StreamDeckButtonConfig(COColor.YELLOW.toString(),
        COColor.BLACK.toString(), "");
    @SuppressWarnings("unused")
    StreamDeckButtonConfig yellowOnBlackConfig = new StreamDeckButtonConfig(COColor.BLACK.toString(),
        COColor.YELLOW.toString(), "");
    @SuppressWarnings("unused")
    StreamDeckButtonConfig activeConfig = new StreamDeckButtonConfig(COColor.GREEN.toString(), COColor.BLACK.toString(),
        "");

    streamdeck.addButton(0, 0, "Shoot from Hub").withInactiveActiveText(orangeConfig, activeConfig, "SHT\nHUB")
        .withActiveSupplier(() -> shooterManager.getShooterOverride() == ShooterOverride.HUB)
        .onTrue(Commands.runOnce(() -> {
          ShooterOverride current = shooterManager.getShooterOverride();
          if (current == ShooterOverride.HUB) {
            shooterManager.setShooterOverride(ShooterOverride.NONE);
          } else {
            shooterManager.setShooterOverride(ShooterOverride.HUB);
          }
        }).ignoringDisable(true));

    streamdeck.addButton(0, 1, "Shoot from Tower").withInactiveActiveText(orangeConfig, activeConfig, "SHT\nTWR")
        .withActiveSupplier(() -> shooterManager.getShooterOverride() == ShooterOverride.TOWER)
        .onTrue(Commands.runOnce(() -> {
          ShooterOverride current = shooterManager.getShooterOverride();
          if (current == ShooterOverride.TOWER) {
            shooterManager.setShooterOverride(ShooterOverride.NONE);
          } else {
            shooterManager.setShooterOverride(ShooterOverride.TOWER);
          }
        }).ignoringDisable(true));

    streamdeck.addButton(2, 7, "Shoot from Pit").withInactiveActiveText(orangeConfig, activeConfig, "SHT\nPIT")
        .withActiveSupplier(() -> shooterManager.getShooterOverride() == ShooterOverride.PIT)
        .and(() -> !RobotState.isFMSAttached())
        .onTrue(Commands.runOnce(() -> {
          ShooterOverride current = shooterManager.getShooterOverride();
          if (current == ShooterOverride.PIT) {
            shooterManager.setShooterOverride(ShooterOverride.NONE);
          } else {
            shooterManager.setShooterOverride(ShooterOverride.PIT);
          }
        }).ignoringDisable(true));

    streamdeck.addButton(0, 2, "Shoot from Trench").withInactiveActiveText(orangeConfig, activeConfig, "SHT\nTCH")
        .withActiveSupplier(() -> shooterManager.getShooterOverride() == ShooterOverride.TRENCH)
        .onTrue(Commands.runOnce(() -> {
          ShooterOverride current = shooterManager.getShooterOverride();
          if (current == ShooterOverride.TRENCH) {
            shooterManager.setShooterOverride(ShooterOverride.NONE);
          } else {
            shooterManager.setShooterOverride(ShooterOverride.TRENCH);
          }
        }).ignoringDisable(true));

    streamdeck.addButton(3, 4, "Box Stow").withInactiveActiveText(orangeConfig, activeConfig, "BOX\nSTW")
        .withActiveSupplier(() -> boxManager.getState() == BoxState.STOWED).onTrue(Commands.runOnce(() -> {
          boxManager.setState(BoxState.STOWED);
        }));
    streamdeck.addButton(2, 4, "Box Extend").withInactiveActiveText(orangeConfig, activeConfig, "BOX\nEXT")
        .withActiveSupplier(() -> boxManager.getState() == BoxState.EXTEND).onTrue(Commands.runOnce(() -> {
          boxManager.setState(BoxState.EXTEND);
        }).ignoringDisable(true));
    streamdeck.addButton(3, 7, "Box Climb").withInactiveActiveText(orangeConfig, activeConfig, "BOX\nCLMB")
        .withActiveSupplier(() -> boxManager.getState() == BoxState.CLIMB).onTrue(Commands.runOnce(() -> {
          boxManager.setState(BoxState.CLIMB);
        }).ignoringDisable(true));
    streamdeck.addButton(2, 5, "Box Zero").withInactiveActiveText(redConfig, activeConfig, "BOX\nZRO")
        .withActiveSupplier(() -> boxManager.getState() == BoxState.EXTEND)
        .onTrue(boxManager.zeroBoxCommand().ignoringDisable(true));

    streamdeck.addButton(0, 3, "Shoot from Corner").withInactiveActiveText(orangeConfig, activeConfig, "SHT\nCNR")
        .withActiveSupplier(() -> shooterManager.getShooterOverride() == ShooterOverride.CORNER)
        .onTrue(Commands.runOnce(() -> {
          ShooterOverride current = shooterManager.getShooterOverride();
          if (current == ShooterOverride.CORNER) {
            shooterManager.setShooterOverride(ShooterOverride.NONE);
          } else {
            shooterManager.setShooterOverride(ShooterOverride.CORNER);
          }
        }).ignoringDisable(true));

    streamdeck.addButton(1, 3, "Reverse Feeder Pulse").withInactiveActiveText(redConfig, activeConfig, "FdREV\nPulse")
        .withActiveSupplier(() -> feederManager.getState() == FeederState.REVERSE)
        .onTrue(Commands.sequence(feederManager.revFeederShoot(), hopperManager.reverseHopper(),
            new WaitCommand(FeederConstants.REVERSE_TIME_SECONDS), feederManager.stopFeederShoot(), hopperManager
                .stopHopper()));

    StreamDeckButton vision1 = streamdeck.addButton(0, 6, "Reset Vision 1").withInactiveActiveText(tealConfig,
        activeConfig, "Viz");
    StreamDeckButton vision2 = streamdeck.addButton(1, 6, "Reset Vision 2").withInactiveActiveText(tealConfig,
        activeConfig, "Viz");
    vision1.and(vision2).onTrue(Commands.runOnce(() -> {
      RobotState.getVisionPose(VisionConstants.visionPoseThresholdSeconds).ifPresent(drive::resetOdometry);
    }).ignoringDisable(true));

    StreamDeckButton gyro1 = streamdeck.addButton(0, 7, "Reset Gyro 1").withInactiveActiveText(tealConfig, activeConfig,
        "Gyr");
    StreamDeckButton gyro2 = streamdeck.addButton(1, 7, "Reset Gyro 2").withInactiveActiveText(tealConfig, activeConfig,
        "Gyr");
    gyro1.and(gyro2).onTrue(Commands.runOnce(() -> {
      drive.resetOdometry(new Pose2d(RobotState.getGlobalPose().getTranslation(), Rotation2d.ZERO));
    }).ignoringDisable(true));

    streamdeck.addButton(1, 0, "Hopper fwd").withInactiveActiveText(tealConfig, activeConfig, "Hop\nFWD")
        .whileTrue(hopper.forward());
    streamdeck.addButton(1, 1, "Hopper stop").withInactiveActiveText(tealConfig, activeConfig, "Hop\nSTOP")
        .withActiveSupplier(() -> hopperManager.getState() == HopperState.IDLE).onTrue(hopperManager.stopHopper());
    streamdeck.addButton(1, 2, "Hopper Rev").withInactiveActiveText(tealConfig, activeConfig, "Hop\nREV")
        .whileTrue(hopper.reverse());

    streamdeck.addButton(3, 0, "Intake UP").withInactiveActiveText(blueConfig, activeConfig, "Int\nUP")
        .whileTrue(intakePivot.stow());
    streamdeck.addButton(3, 1, "Intake Down").withInactiveActiveText(blueConfig, activeConfig, "Int\nDWN")
        .withActiveSupplier(() -> intakeManager.getState() == IntakeState.DOWNSTOPPED).onTrue(Commands.runOnce(() -> {
          intakeManager.setState(IntakeState.DOWNSTOPPED);
        }));
    streamdeck.addButton(3, 2, "Intake Roller FWD").withInactiveActiveText(blueConfig, activeConfig, "Int\nFWD")
        .whileTrue(intakeRoller.reverse());

    streamdeck.addButton(3, 3, "Intake Roller REV").withInactiveActiveText(blueConfig, activeConfig, "Int\nREV")
        .whileTrue(intakeRoller.reverse());
    streamdeck.addButton(2, 6, "Hood Zero").withInactiveActiveText(redConfig, activeConfig, "HOOD\nZRO")
        .onTrue(hood.zeroHoodCommand().ignoringDisable(true));

    streamdeck.addButton(2, 3, "Override Box Extend").withInactiveActiveText(orangeConfig, activeConfig, "BOX\nOVR")
        .withActiveSupplier(() -> boxManager.getBoxOverride() == BoxState.EXTEND).onTrue(Commands.runOnce(() -> {
          if (boxManager.getBoxOverride() == BoxState.EXTEND) {
            boxManager.setBoxOverride(BoxState.NONE);
          } else {
            boxManager.setBoxOverride(BoxState.EXTEND);
          }
        }));

    streamdeck.addButton(2, 2, "DisableSpinUp").withInactiveActiveText(blackConfig, activeConfig, "NO\nSPIN")
        .withActiveSupplier(() -> RobotState.spinUpDisabled)
        .onTrue(Commands.runOnce(() -> RobotState.toggleSpinUpDisabled()));

    streamdeck.addButton(0, 5, "X Lock").withInactiveActiveText(tealConfig, activeConfig, "XLK")
        .whileTrue(drive.XStop().withName("XLock"));

    streamdeck.addButton(3, 5, "We Win Auto").withInactiveActiveText(blackConfig, tealConfig, "W")
        .withActiveSupplier(() -> HubStateTracker.whoWonAuto() == AutoResult.WIN).onTrue(Commands.runOnce(() -> {
          HubStateTracker.setAutoWinner(AutoResult.WIN);
        }).ignoringDisable(true));
    streamdeck.addButton(3, 6, "We Lose Auto").withInactiveActiveText(blackConfig, tealConfig, "L")
        .withActiveSupplier(() -> HubStateTracker.whoWonAuto() == AutoResult.LOSE).onTrue(Commands.runOnce(() -> {
          HubStateTracker.setAutoWinner(AutoResult.LOSE);
        }).ignoringDisable(true));

    streamdeck.addButton(2, 0, "Left Climb On Held").withInactiveActiveText(tealConfig, activeConfig, "LCLB\nALGN")
        .whileTrue(boxManager.setExtend().andThen(drive.autoClimb(ClimbSide.LEFT)));
    streamdeck.addButton(2, 1, "Right Climb On Held").withInactiveActiveText(tealConfig, activeConfig, "RCLB\nALGN")
        .whileTrue(boxManager.setExtend().andThen(drive.autoClimb(ClimbSide.RIGHT)));
  }
}
