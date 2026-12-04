package frc.robot.humanControls;

import frc.lib.util.LoggedTunableNumber;
import frc.robot.HubStateTracker;
import frc.robot.RobotContainer;
import frc.robot.RobotState;
import frc.robot.commands.EitherUpdateCommandsCommand;
import frc.robot.commands.Rumble;
import frc.robot.subsystems.box.Box;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.feeder.Feeder;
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
import frc.robot.subsystems.shooter.Hood;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterManager;
import frc.robot.subsystems.shooter.ShooterManager.ShooterOverride;
import frc.robot.subsystems.vision.VisionConstants;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.WaitCommand;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.networktables.NetworkTableInstance;

public class DriverControls {
  private final RobotContainer container;
  private final DriverXboxController controller;
  private final Drive drive;
  private final Hopper hopper;
  private final Box box;
  private final Feeder feeder;
  private final FeederManager feederManager;
  private final HopperManager hopperManager;
  private final IntakeRoller intakeRoller;
  private final IntakePivot intakePivot;
  private final IntakeManager intakeManager;
  private final Hood hood;
  private final Shooter shooter;
  private final ShooterManager shooterManager;
  private final LoggedTunableNumber hopperRevTime =
      new LoggedTunableNumber("Hopper Reverse Time", 0.2);

  private final Debouncer boxDebouncer = new Debouncer(0.2);

  private final Trigger teleopGate =
      new Trigger(org.wpilib.driverstation.RobotState::isTeleopEnabled);

  public DriverControls(RobotContainer container) {
    this.container = container;
    controller = container.getController();
    drive = container.getDrive();
    hopper = container.getHopper();
    intakeRoller = container.getIntakeRoller();
    intakePivot = container.getIntakePivot();
    intakeManager = container.getIntakeManager();
    box = container.getBox();
    feeder = container.getFeeder();
    feederManager = container.getFeederManager();
    hopperManager = container.getHopperManager();
    hood = container.getHood();
    shooter = container.getShooter();
    shooterManager = container.getShooterManager();

    configureBindings();
  }

  private void configureBindings() {
    controller
        .a()
        .and(teleopGate)
        .onTrue(
            Commands.either(
                Commands.runOnce(
                    () -> {
                      drive.resetOdometry(
                          RobotState.getVisionPose(VisionConstants.visionPoseThresholdSeconds)
                              .get());
                    }),
                new Rumble(controller.getHID(), 1, 1, RumbleType.LEFT_RUMBLE)
                    .alongWith(new Rumble(controller.getHID(), 1, 1, RumbleType.RIGHT_RUMBLE)),
                () ->
                    RobotState.getVisionPose(VisionConstants.visionPoseThresholdSeconds)
                        .isPresent()));

    Command autoshootCommand =
        Commands.parallel(
            shooterManager.startShooting(),
            Commands.runOnce(
                () -> {
                  controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, 0.2);
                  controller.getHID().setRumble(RumbleType.RIGHT_RUMBLE, 0.2);
                }),
            Commands.sequence(
                hopperManager.reverseHopper(),
                feederManager.revFeederShoot(),
                new WaitCommand(HopperConstants.hopperRevTime),
                hopperManager.stopHopper(),
                feederManager.startFeederShoot()),
            drive.autoRotateToHubAndXWheel().asProxy(),
            Commands.parallel(
                    Commands.sequence(
                            Commands.waitUntil(
                                () ->
                                    (shooter.isAtSetpoint()
                                        && hood.isAtSetpoint()
                                        && drive.isAutoAlignAtSetpoint())),
                            Commands.parallel(hopperManager.runHopper())
                                .until(
                                    () ->
                                        !shooter.isAtSetpoint()
                                            || !drive.isAutoAlignAtSetpoint()
                                            || !hood.isAtSetpoint()))
                        .repeatedly(),
                    Commands.sequence(
                        Commands.waitUntil(
                            () ->
                                (shooter.isAtSetpoint()
                                    && drive.isAutoAlignAtSetpoint()
                                    && hood.isAtSetpoint())),
                        intakeManager.pushIntakeUP(),
                        Commands.waitUntil(
                            () -> intakePivot.isAtSetpoint(IntakeConstants.kIntakePushingAngleRad)),
                        box.setPushingStow()))
                //         ,
                // Commands.sequence(
                //         Commands.waitUntil(() -> (boxDebouncer.calculate(
                //                 box.isAtSetpoint(BoxConstants.BOX_STOW_POSITION_METERS)))),
                //         intakeManager.pushIntakeUP()))
                .finallyDo(
                    () -> {
                      shooterManager.setShooting(false);
                      feederManager.setFeederState(FeederState.IDLE);
                      intakeManager.setIntakeState(IntakeState.DOWNSTOPPED);
                      hopperManager.setHopperState(HopperState.IDLE);
                      controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, 0);
                      controller.getHID().setRumble(RumbleType.RIGHT_RUMBLE, 0);
                    }),
            new Rumble(controller.getHID(), 3, 1, RumbleType.LEFT_RUMBLE)
                .alongWith(new Rumble(controller.getHID(), 3, 1, RumbleType.RIGHT_RUMBLE))
                .onlyIf(
                    () -> {
                      return HubStateTracker.cantShoot();
                    })
                .finallyDo(
                    () -> {
                      controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, 0.0);
                      controller.getHID().setRumble(RumbleType.RIGHT_RUMBLE, 0.0);
                    }));

    Command autoshootWithOverrideCommand =
        Commands.parallel(
            shooterManager.startShooting(),
            Commands.sequence(
                hopperManager.reverseHopper(),
                feederManager.revFeederShoot(),
                new WaitCommand(HopperConstants.hopperRevTime),
                hopperManager.stopHopper(),
                feederManager.startFeederShoot()),
            new EitherUpdateCommandsCommand(
                drive.XStopRequire(),
                drive.joystickDrive(
                    () -> -controller.getLeftY(),
                    () -> -controller.getLeftX(),
                    () -> -controller.getRightX(),
                    () -> -controller.getRightY(),
                    container),
                controller.b()),
            Commands.parallel(
                    Commands.sequence(
                            Commands.waitUntil(
                                () ->
                                    (shooter.isAtSetpoint()
                                        && hood.isAtSetpoint())),
                            Commands.parallel(hopperManager.runHopper())
                                .until(
                                    () ->
                                        !shooter.isAtSetpoint()
                                            || !hood.isAtSetpoint()))
                        .repeatedly(),
                    Commands.sequence(
                        Commands.waitUntil(
                            () ->
                                (shooter.isAtSetpoint()
                                    && hood.isAtSetpoint())),
                        intakeManager.pushIntakeUP(),
                        Commands.waitUntil(
                            () -> intakePivot.isAtSetpoint(IntakeConstants.kIntakePushingAngleRad)),
                        box.setPushingStow()))
                .finallyDo(
                    () -> {
                      shooterManager.setShooting(false);
                      feederManager.setFeederState(FeederState.IDLE);
                      intakeManager.setIntakeState(IntakeState.DOWNSTOPPED);
                      hopperManager.setHopperState(HopperState.IDLE);
                      controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, 0);
                      controller.getHID().setRumble(RumbleType.RIGHT_RUMBLE, 0);
                    }),
            new Rumble(controller.getHID(), 3, 1, RumbleType.LEFT_RUMBLE)
                .alongWith(new Rumble(controller.getHID(), 3, 1, RumbleType.RIGHT_RUMBLE))
                .onlyIf(
                    () -> {
                      return HubStateTracker.cantShoot();
                    })
                .finallyDo(
                    () -> {
                      controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, 0.0);
                      controller.getHID().setRumble(RumbleType.RIGHT_RUMBLE, 0.0);
                    }));

    controller
        .b()
        .and(teleopGate)
        .onTrue(
            Commands.runOnce(
                () -> {
                  NetworkTableInstance.getDefault()
                      .getTable("SmartDashboard")
                      .getEntry("Drive/isXLocked")
                      .setBoolean(true);
                }))
        .onFalse(
            Commands.runOnce(
                () -> {
                  NetworkTableInstance.getDefault()
                      .getTable("SmartDashboard")
                      .getEntry("Drive/isXLocked")
                      .setBoolean(false);
                }));
    controller
        .y()
        .and(teleopGate)
        .toggleOnTrue(
            Commands.either(
                autoshootCommand,
                autoshootWithOverrideCommand,
                () -> shooterManager.getShooterOverride() == ShooterOverride.NONE));

    controller
        .leftBumper()
        .and(teleopGate)
        .whileTrue(Commands.run(() -> intakeManager.setIntakeState(IntakeState.INTAKING)));

    controller
        .leftBumper()
        .and(teleopGate)
        .debounce(0.1, DebounceType.FALLING)
        .onFalse(Commands.runOnce(() -> intakeManager.setIntakeState(IntakeState.DOWNSTOPPED)));

    controller.rightBumper().and(teleopGate).onTrue(intakeManager.stowIntake());
    controller
        .rightTrigger(0.2)
        .and(teleopGate)
        .onTrue(Commands.either(box.setPushingStow(), box.setExtend(), () -> box.isBoxTopHalf()));

    controller
        .dpadUpOnly()
        .and(teleopGate)
        .onTrue(
            Commands.runOnce(
                () -> {
                  drive.toggleRotateHeading();
                }))
        .onFalse(
            Commands.runOnce(
                () -> {
                  drive.toggleRotateHeading();
                }));

    Command passCommand =
        withPassing(
            Commands.parallel(
                shooterManager.startShooting(),
                drive.moveOnshootToDS(() -> -controller.getLeftY(), () -> -controller.getLeftX()),
                Commands.sequence(
                    hopperManager.reverseHopperFor(HopperConstants.hopperRevTime),
                    feederManager.startFeederShoot(),
                    Commands.parallel(
                            Commands.sequence(
                                    Commands.waitUntil(
                                        () -> (shooter.isAtSetpoint())),
                                    Commands.parallel(hopperManager.runHopper())
                                        .until(
                                            () ->
                                                !shooter.isAtSetpoint()))
                                .repeatedly(),
                            Commands.sequence(
                                Commands.waitUntil(
                                    () -> (shooter.isAtSetpoint())),
                                intakeManager.pushIntakeUP()))
                        .finallyDo(
                            () -> {
                              shooterManager.setShooting(false);
                              feederManager.setFeederState(FeederState.IDLE);
                              intakeManager.setIntakeState(IntakeState.DOWNSTOPPED);
                              hopperManager.setHopperState(HopperState.IDLE);
                            }))));

    // X without Left Trigger → normal pass
    controller.x().and(teleopGate).whileTrue(passCommand);

    // Left Trigger without X → eject
    controller
        .leftTrigger(0.2)
        .and(teleopGate)
        .whileTrue(
            intakePivot
                .ejectingCommand()
                .alongWith(intakeRoller.intakeREVCommand())
                .alongWith(hopper.hopperREVCommand()));

    // Todo: Uncomment trigger since rn we don't want to randomly turn
    // new Trigger(() -> RobotState.isNearBumps()
    //                 && RobotState.willCrossBumpInTheFuture(
    //
    // robotState.getPredictedFieldToRobot(DriveConstants.BUMP_PREDICTION_LOOKAHEAD_SECONDS)))
    //         .whileTrue(drive.joystickDriveOverBump(
    //                 () -> -controller.getLeftY(), () -> -controller.getLeftX(), () ->
    // -controller.getRightX()));

  }

  private Command withPassing(Command command) {
    ShooterOverride[] previousOverride = new ShooterOverride[1];
    return Commands.runOnce(
            () -> {
              previousOverride[0] = shooterManager.getShooterOverride();
              shooterManager.setShooterOverride(ShooterOverride.PASSING);
            })
        .andThen(command)
        .finallyDo(() -> shooterManager.setShooterOverride(previousOverride[0]));
  }

  // https://github.com/FRC3476/FRC-2026-Rebuilt/pull/154#issuecomment-4079125268
  private Command autoShootWithOverrideCommand() {
    return Commands.parallel(
        shooterManager.startShooting(),
        Commands.sequence(
            hopperManager.reverseHopper(),
            new WaitCommand(HopperConstants.hopperRevTime),
            hopperManager.stopHopper(),
            feederManager.startFeederShoot()),
        Commands.sequence(
                Commands.waitUntil(() -> (shooter.isAtSetpoint())),
                hopperManager
                    .runHopper()
                    .until(() -> !shooter.isAtSetpoint()))
            .repeatedly()
            .finallyDo(
                () -> {
                  shooterManager.setShooting(false);
                  feederManager.setFeederState(FeederState.IDLE);
                  hopperManager.setHopperState(HopperState.IDLE);
                }));
  }
}
