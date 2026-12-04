package frc.robot.humanControls;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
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

public class DriverControls {
    private final RobotContainer container;
    private final CommandXboxController controller;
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
    private final LoggedTunableNumber hopperRevTime = new LoggedTunableNumber("Hopper Reverse Time", 0.2);

    private final Debouncer boxDebouncer = new Debouncer(0.2);

    private final Trigger teleopGate = new Trigger(DriverStation::isTeleopEnabled);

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
                .onTrue(Commands.either(
                        Commands.runOnce(() -> {
                            drive.resetOdometry(RobotState.getVisionPose(VisionConstants.visionPoseThresholdSeconds)
                                    .get());
                        }),
                        new Rumble(controller, 1, 1, RumbleType.kBothRumble),
                        () -> RobotState.getVisionPose(VisionConstants.visionPoseThresholdSeconds)
                                .isPresent()));

        Command autoshootCommand = Commands.parallel(
                shooterManager.startShooting(),
                Commands.runOnce(() -> controller.setRumble(RumbleType.kBothRumble, 0.2)),
                Commands.sequence(
                        hopperManager.reverseHopper(),
                        feederManager.revFeederShoot(),
                        new WaitCommand(HopperConstants.hopperRevTime),
                        hopperManager.stopHopper(),
                        feederManager.startFeederShoot()),
                drive.autoRotateToHubAndXWheel().asProxy(),
                Commands.parallel(
                                Commands.sequence(
                                                Commands.waitUntil(() -> (shooter.isAtSetpoint()
                                                        && hood.isAtSetpoint()
                                                        && feeder.isAtSetpoint()
                                                        && drive.isAutoAlignAtSetpoint())),
                                                Commands.parallel(hopperManager.runHopper())
                                                        .until(() -> !shooter.isAtSetpoint()
                                                                || !feeder.isAtSetpoint()
                                                                || !drive.isAutoAlignAtSetpoint()
                                                                || !hood.isAtSetpoint()))
                                        .repeatedly(),
                                Commands.sequence(
                                        Commands.waitUntil(() -> (shooter.isAtSetpoint()
                                                && feeder.isAtSetpoint()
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
                        .finallyDo(() -> {
                            shooterManager.setShooting(false);
                            feederManager.setFeederState(FeederState.IDLE);
                            intakeManager.setIntakeState(IntakeState.DOWNSTOPPED);
                            hopperManager.setHopperState(HopperState.IDLE);
                            controller.setRumble(RumbleType.kBothRumble, 0);
                        }),
                new Rumble(controller, 3, 1, RumbleType.kBothRumble)
                        .onlyIf(() -> {
                            return HubStateTracker.cantShoot();
                        })
                        .finallyDo(() -> controller.setRumble(RumbleType.kBothRumble, 0.0)));

        Command autoshootWithOverrideCommand = Commands.parallel(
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
                                                Commands.waitUntil(() -> (shooter.isAtSetpoint()
                                                        && feeder.isAtSetpoint()
                                                        && hood.isAtSetpoint())),
                                                Commands.parallel(hopperManager.runHopper())
                                                        .until(() -> !shooter.isAtSetpoint()
                                                                || !feeder.isAtSetpoint()
                                                                || !hood.isAtSetpoint()))
                                        .repeatedly(),
                                Commands.sequence(
                                        Commands.waitUntil(() -> (shooter.isAtSetpoint()
                                                && feeder.isAtSetpoint()
                                                && hood.isAtSetpoint())),
                                        intakeManager.pushIntakeUP(),
                                        Commands.waitUntil(
                                                () -> intakePivot.isAtSetpoint(IntakeConstants.kIntakePushingAngleRad)),
                                        box.setPushingStow()))
                        .finallyDo(() -> {
                            shooterManager.setShooting(false);
                            feederManager.setFeederState(FeederState.IDLE);
                            intakeManager.setIntakeState(IntakeState.DOWNSTOPPED);
                            hopperManager.setHopperState(HopperState.IDLE);
                            controller.setRumble(RumbleType.kBothRumble, 0);
                        }),
                new Rumble(controller, 3, 1, RumbleType.kBothRumble)
                        .onlyIf(() -> {
                            return HubStateTracker.cantShoot();
                        })
                        .finallyDo(() -> controller.setRumble(RumbleType.kBothRumble, 0.0)));

        controller
                .b()
                .and(teleopGate)
                .onTrue(Commands.runOnce(() -> {
                    SmartDashboard.putBoolean("Drive/isXLocked", true);
                }))
                .onFalse(Commands.runOnce(() -> {
                    SmartDashboard.putBoolean("Drive/isXLocked", false);
                }));
        controller
                .y()
                .and(teleopGate)
                .toggleOnTrue(Commands.either(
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
                .debounce(0.1, DebounceType.kFalling)
                .onFalse(Commands.runOnce(() -> intakeManager.setIntakeState(IntakeState.DOWNSTOPPED)));

        controller.rightBumper().and(teleopGate).onTrue(intakeManager.stowIntake());
        controller
                .rightTrigger(0.2)
                .and(teleopGate)
                .onTrue(Commands.either(box.setPushingStow(), box.setExtend(), () -> box.isBoxTopHalf()));

        controller
                .povUp()
                .and(teleopGate)
                .onTrue(Commands.runOnce(() -> {
                    drive.toggleRotateHeading();
                }))
                .onFalse(Commands.runOnce(() -> {
                    drive.toggleRotateHeading();
                }));

        Command passCommand = withPassing(Commands.parallel(
                shooterManager.startShooting(),
                drive.moveOnshootToDS(() -> -controller.getLeftY(), () -> -controller.getLeftX()),
                Commands.sequence(
                        hopperManager.reverseHopper(),
                        new WaitCommand(HopperConstants.hopperRevTime),
                        hopperManager.stopHopper(),
                        feederManager.startFeederShoot(),
                        Commands.parallel(
                                        Commands.sequence(
                                                        Commands.waitUntil(() ->
                                                                (shooter.isAtSetpoint() && feeder.isAtSetpoint())),
                                                        Commands.parallel(hopperManager.runHopper())
                                                                .until(() -> !shooter.isAtSetpoint()
                                                                        || !feeder.isAtSetpoint()))
                                                .repeatedly(),
                                        Commands.sequence(
                                                Commands.waitUntil(
                                                        () -> (shooter.isAtSetpoint() && feeder.isAtSetpoint())),
                                                intakeManager.pushIntakeUP()))
                                .finallyDo(() -> {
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
                .whileTrue(intakePivot
                        .ejectingCommand()
                        .alongWith(intakeRoller.intakeREVCommand())
                        .alongWith(hopper.hopperREVCommand()));

        // Todo: Uncomment trigger since rn we don't want to randomly turn
        // new Trigger(() -> RobotState.isNearBumps()
        //                 && RobotState.willCrossBumpInTheFuture(
        //
        // robotState.getPredictedFieldToRobot(DriveConstants.BUMP_PREDICTION_LOOKAHEAD_SECONDS)))
        //         .whileTrue(drive.joystickDriveOverBump(
        //                 () -> -controller.getLeftY(), () -> -controller.getLeftX(), () -> -controller.getRightX()));

    }

    private Command withPassing(Command command) {
        ShooterOverride[] previousOverride = new ShooterOverride[1];
        return Commands.runOnce(() -> {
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
                                Commands.waitUntil(() -> (shooter.isAtSetpoint() && feeder.isAtSetpoint())),
                                hopperManager
                                        .runHopper()
                                        .until(() -> !shooter.isAtSetpoint() || !feeder.isAtSetpoint()))
                        .repeatedly()
                        .finallyDo(() -> {
                            shooterManager.setShooting(false);
                            feederManager.setFeederState(FeederState.IDLE);
                            hopperManager.setHopperState(HopperState.IDLE);
                        }));
    }
}
