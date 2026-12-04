package first.robot.humancontrols;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.WaitCommand;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.math.filter.Debouncer.DebounceType;

import first.robot.HubStateTracker;
import first.robot.RobotContainer;
import first.robot.RobotState;
import first.robot.commands.EitherUpdateCommandsCommand;
import first.robot.commands.Rumble;
import first.robot.subsystems.box.Box;
import first.robot.subsystems.box.BoxManager;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.feeder.FeederManager;
import first.robot.subsystems.feeder.FeederConstants.FeederState;
import first.robot.subsystems.hopper.HopperConstants;
import first.robot.subsystems.hopper.HopperManager;
import first.robot.subsystems.hopper.HopperConstants.HopperState;
import first.robot.subsystems.intake.IntakeConstants;
import first.robot.subsystems.intake.IntakeManager;
import first.robot.subsystems.intake.IntakePivot;
import first.robot.subsystems.intake.IntakeConstants.IntakeState;
import first.robot.subsystems.shooter.ShooterManager;
import first.robot.subsystems.shooter.ShooterConstants.ShooterOverride;
import first.robot.subsystems.shooter.ShooterConstants.ShooterState;
import first.robot.subsystems.vision.VisionConstants;

public class DriverControls {
  private final RobotContainer container;
  private final DriverXboxController controller;
  private final Drive drive;
  private final Box box;
  private final BoxManager boxManager;
  private final FeederManager feederManager;
  private final HopperManager hopperManager;
  private final IntakePivot intakePivot;
  private final IntakeManager intakeManager;
  private final ShooterManager shooterManager;

  private final Trigger teleopGate = new Trigger(org.wpilib.driverstation.RobotState::isTeleopEnabled);

  public DriverControls(RobotContainer container) {
    this.container = container;
    controller = container.getController();
    drive = container.getDrive();
    intakePivot = container.getIntakePivot();
    intakeManager = container.getIntakeManager();
    box = container.getBox();
    boxManager = container.getBoxManager();
    feederManager = container.getFeederManager();
    hopperManager = container.getHopperManager();
    shooterManager = container.getShooterManager();
    configureBindings();
  }

  private void configureBindings() {
    controller.a().and(teleopGate).onTrue(Commands.either(Commands.runOnce(() -> {
      drive.resetOdometry(RobotState.getVisionPose(VisionConstants.visionPoseThresholdSeconds).get());
    }), new Rumble(controller.getHID(), 1, 1, RumbleType.LEFT_RUMBLE)
        .alongWith(new Rumble(controller.getHID(), 1, 1, RumbleType.RIGHT_RUMBLE)),
        () -> RobotState.getVisionPose(VisionConstants.visionPoseThresholdSeconds).isPresent()));

    Command autoshootCommand = Commands.parallel(
        shooterManager.startShooting(),
        Commands.runOnce(() -> {
          controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, 0.2);
          controller.getHID().setRumble(RumbleType.RIGHT_RUMBLE, 0.2);
        }),
        Commands.sequence(
            hopperManager.reverseHopper(),
            feederManager.revFeederShoot(),
            new WaitCommand(HopperConstants.HOPPER_REVERSE_TIME_SECONDS),
            hopperManager.stopHopper(),
            feederManager.startFeederShoot()),
        drive.autoRotateToHubAndXWheel().asProxy(),
        Commands.parallel(
            Commands.sequence(
                Commands.waitUntil(
                    () -> shooterManager.isAtSetpoint() && drive.isAutoAlignAtSetpoint()),
                hopperManager.runHopper().until(
                    () -> !shooterManager.isAtSetpoint() || !drive.isAutoAlignAtSetpoint()))
                .repeatedly(),
            Commands.sequence(
                Commands.waitUntil(
                    () -> shooterManager.isAtSetpoint() && drive.isAutoAlignAtSetpoint())),
            intakeManager.pushUp(),
            Commands.waitUntil(() -> intakePivot.isAtSetpoint(IntakeConstants.PUSHING_ANGLE_RAD)),
            boxManager.setPushingStow()).finallyDo(() -> {
              shooterManager.setState(ShooterState.IDLE);
              feederManager.setState(FeederState.IDLE);
              intakeManager.setState(IntakeState.DOWNSTOPPED);
              hopperManager.setState(HopperState.IDLE);
              controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, 0);
              controller.getHID().setRumble(RumbleType.RIGHT_RUMBLE, 0);
            }),
        new Rumble(controller.getHID(), 3, 1, RumbleType.LEFT_RUMBLE)
            .alongWith(new Rumble(controller.getHID(), 3, 1, RumbleType.RIGHT_RUMBLE))
            .onlyIf(() -> HubStateTracker.cantShoot())
            .finallyDo(() -> {
              controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, 0.0);
              controller.getHID().setRumble(RumbleType.RIGHT_RUMBLE, 0.0);
            }));

    Command autoshootWithOverrideCommand = Commands.parallel(shooterManager.startShooting(),
        Commands.sequence(hopperManager.reverseHopper(), feederManager.revFeederShoot(),
            new WaitCommand(HopperConstants.HOPPER_REVERSE_TIME_SECONDS), hopperManager.stopHopper(),
            feederManager.startFeederShoot()),
        new EitherUpdateCommandsCommand(drive.XStopRequire(),
            drive.joystickDrive(() -> -controller.getLeftY(), () -> -controller.getLeftX(),
                () -> -controller.getRightX(), () -> -controller.getRightY(), container),
            controller.b()),
        Commands.parallel(
            Commands.sequence(Commands.waitUntil(shooterManager::isAtSetpoint),
                hopperManager.runHopper()
                    .until(() -> !shooterManager.isAtSetpoint())
                    .repeatedly(),
                Commands.sequence(Commands.waitUntil(shooterManager::isAtSetpoint),
                    intakeManager.pushUp(),
                    Commands.waitUntil(() -> intakePivot.isAtSetpoint(IntakeConstants.PUSHING_ANGLE_RAD)),
                    boxManager.setPushingStow())))
            .finallyDo(() -> {
              shooterManager.setState(ShooterState.IDLE);
              feederManager.setState(FeederState.IDLE);
              intakeManager.setState(IntakeState.DOWNSTOPPED);
              hopperManager.setState(HopperState.IDLE);
              controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, 0);
              controller.getHID().setRumble(RumbleType.RIGHT_RUMBLE, 0);
            }),
        new Rumble(controller.getHID(), 3, 1, RumbleType.LEFT_RUMBLE)
            .alongWith(new Rumble(controller.getHID(), 3, 1, RumbleType.RIGHT_RUMBLE)).onlyIf(() -> {
              return HubStateTracker.cantShoot();
            }).finallyDo(() -> {
              controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, 0.0);
              controller.getHID().setRumble(RumbleType.RIGHT_RUMBLE, 0.0);
            }));

    controller.y().and(teleopGate).toggleOnTrue(Commands.either(autoshootCommand, autoshootWithOverrideCommand,
        () -> shooterManager.getShooterOverride() == ShooterOverride.NONE));

    controller.leftBumper().and(teleopGate).whileTrue(intakeManager.intake().repeatedly());

    controller.leftBumper().and(teleopGate).debounce(0.1, DebounceType.FALLING)
        .onFalse(intakeManager.downstop());

    controller.rightBumper().and(teleopGate).onTrue(intakeManager.stow());
    controller.rightTrigger(0.2).and(teleopGate)
        .onTrue(Commands.either(boxManager.setPushingStow(), boxManager.setExtend(), () -> box.isBoxTopHalf()));

    controller.dpadUpOnly().and(teleopGate).onTrue(Commands.runOnce(() -> {
      drive.toggleRotateHeading();
    })).onFalse(Commands.runOnce(() -> {
      drive.toggleRotateHeading();
    }));

    Command passCommand = Commands.parallel(shooterManager.startPassing(),
        drive.moveOnshootToDS(() -> -controller.getLeftY(), () -> -controller.getLeftX()),
        Commands.sequence(hopperManager.reverseHopperFor(HopperConstants.HOPPER_REVERSE_TIME_SECONDS),
            feederManager.startFeederShoot(),
            Commands
                .parallel(
                    Commands
                        .sequence(Commands.waitUntil(shooterManager::isAtSetpoint),
                            Commands.parallel(hopperManager.runHopper()).until(() -> !shooterManager.isAtSetpoint()))
                        .repeatedly(),
                    Commands.sequence(Commands.waitUntil(shooterManager::isAtSetpoint), intakeManager.pushUp()))
                .finallyDo(() -> {
                  shooterManager.setState(ShooterState.IDLE);
                  feederManager.setState(FeederState.IDLE);
                  intakeManager.setState(IntakeState.DOWNSTOPPED);
                  hopperManager.setState(HopperState.IDLE);
                })));

    // X without Left Trigger → normal pass
    controller.x().and(teleopGate).whileTrue(passCommand);

    // Left Trigger without X → eject
    controller.leftTrigger(0.2).and(teleopGate)
        .whileTrue(intakeManager.eject().alongWith(hopperManager.reverseHopper()).repeatedly());
  }
}
