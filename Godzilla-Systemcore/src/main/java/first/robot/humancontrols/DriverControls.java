package first.robot.humancontrols;

import first.robot.subsystems.endeffector.ClawManager;

import first.lib.util.PoseUtils;
import first.robot.subsystems.climb.ClimbConstants;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.subsystems.endeffector.EndEffectorConstants.ClawState;
import first.robot.subsystems.intake.IntakeConstants.IntakeState;
import first.robot.field.FieldConstants;
import first.robot.field.FieldUtils;
import first.robot.RobotContainer;
import first.robot.RobotState;
import first.robot.commands.DriveCommands;
import first.robot.commands.GarageDriveToPoseCommand;
import first.robot.commands.ParallelDriveCommand;
import first.robot.commands.Rumble;
import first.robot.subsystems.climb.ClimbRoller;
import first.robot.subsystems.drive.DriveSubsystem;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.endeffector.Claw;
import first.robot.subsystems.endeffector.EndEffector;
import first.robot.subsystems.intake.IntakeManager;
import first.robot.subsystems.superstructure.CoralStateTracker;
import first.robot.subsystems.superstructure.CoralStateTracker.CoralPosition;
import first.robot.subsystems.superstructure.Superstructure;
import first.robot.subsystems.superstructure.SuperstructureState;
import java.util.Set;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.ConditionalCommand;
import org.wpilib.command2.WaitCommand;
import org.wpilib.command2.WaitUntilCommand;
import org.wpilib.command2.button.CommandNiDsXboxController;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public class DriverControls {
  private final RobotContainer container;
  private final DriveSubsystem drive;
  private final Superstructure superstructure;
  private final IntakeManager intakeManager;
  private final Claw claw;
  private final ClawManager clawManager;
  private final CommandNiDsXboxController controller;
  private final ClimbRoller climbRoller;
  private final RobotState robotState;
  private final Elevator elevator;
  private final EndEffector endEffector;
  private Command scoreCommand;
  private Command scoreCommandNoRumble;

  public DriverControls(
      RobotContainer container, CommandNiDsXboxController controller, RobotState robotState) {
    this.container = container;
    this.controller = controller;
    this.robotState = robotState;
    drive = container.getDrive();
    superstructure = container.getSuperStructure();
    intakeManager = container.getIntakeManager();
    claw = container.getClaw();
    clawManager = container.getClawManager();
    climbRoller = container.getClimbRoller();
    elevator = container.getElevator();
    endEffector = container.getEndEffector();
    configureXboxBindings();
  }

  /** Use this method to define your button->command mappings. */
  private void configureXboxBindings() {

    // Lock to angle when button is held
    controller
        .b()
        .whileTrue(
            DriveCommands.driveAtAngle(
                drive,
                () -> -controller.getLeftY(),
                () -> -controller.getLeftX(),
                () -> {
                  if (climbRoller.getClimbing()) {
                    return FieldUtils.isRedAlliance()
                        ? Rotation2d.fromDegrees(ClimbConstants.CLIMB_ANGLE_SNAP)
                        : Rotation2d.fromDegrees(ClimbConstants.CLIMB_ANGLE_SNAP)
                            .plus(Rotation2d.k180deg);
                  } else if (RobotState.hasAlgae()) {
                    return RobotState.getGlobalPose().getRotation().getCos() < 0
                        ? Rotation2d.k180deg
                        : Rotation2d.ZERO;
                  } else {
                    return FieldUtils.getClosestReef().getPose().getRotation();
                  }
                }));

    // // Auto Align
    controller
        .a()
        .whileTrue(
            Commands.either(
                Commands.defer(
                    () -> {
                      Rotation2d targetRotation;
                      int controllerDirMultiplier;
                      if (RobotState.getGlobalPose().getRotation().getCos() > 0) {
                        controllerDirMultiplier = -1;
                        targetRotation = Rotation2d.ZERO;
                      } else {
                        controllerDirMultiplier = 1;
                        targetRotation = Rotation2d.k180deg;
                      }
                      if (FieldUtils.isOnRedSide()) {
                        return new ParallelDriveCommand(
                            drive,
                            () -> new Pose2d(
                                FieldConstants.halfFieldLength
                                    + (FieldUtils.facingBarge()
                                        ? DriveConstants.AUTO_ALIGN_BARGE_FORWARD_PERPENDICULAR_OFFSET
                                        : DriveConstants.AUTO_ALIGN_BARGE_BACKWARD_PERPENDICULAR_OFFSET),
                                0,
                                targetRotation),
                            () -> controllerDirMultiplier * controller.getLeftX());
                      } else {
                        return new ParallelDriveCommand(
                            drive,
                            () -> new Pose2d(
                                FieldConstants.halfFieldLength
                                    - (FieldUtils.facingBarge()
                                        ? DriveConstants.AUTO_ALIGN_BARGE_FORWARD_PERPENDICULAR_OFFSET
                                        : DriveConstants.AUTO_ALIGN_BARGE_BACKWARD_PERPENDICULAR_OFFSET),
                                0,
                                targetRotation),
                            () -> controllerDirMultiplier * controller.getLeftX());
                      }
                    },
                    Set.of(drive)),
                new GarageDriveToPoseCommand(
                    container,
                    () -> PoseUtils.getPerpendicularOffsetPose(
                        FieldUtils.getChosenReefPole(() -> controller.getLeftX()).getPose(),
                        DriveConstants.AUTO_ALIGN_PERPENDICULAR_OFFSET)),
                () -> RobotState.hasAlgae()));

    // Ground algae intake
    controller
        .rightBumper()
        .onTrue(
            Commands.either(
                new Rumble(controller, 0.25, 0.5, RumbleType.LEFT_RUMBLE)
                    .alongWith(new Rumble(controller, 0.25, 0.5, RumbleType.RIGHT_RUMBLE)),
                Commands.sequence(
                    superstructure.setStateCommand(
                        SuperstructureState.INTAKE_ALGAE_GROUND, "GROUND ALGAE"),
                    new WaitCommand(0.05),
                    clawManager.setClawStateCommand(ClawState.ALGAE)),
                claw::isCoralInClaw));

    controller
        .leftBumper()
        .whileTrue(intakeManager.setIntakeStateCommand(IntakeState.REJECT_CORAL))
        .onFalse(intakeManager.setIntakeStateCommand(IntakeState.IDLE));

    // Superstructure Stow
    controller
        .getHID().povLeft()
        .onTrue(
            Commands.parallel(
                Commands.either(
                    superstructure.setStateCommand(SuperstructureState.STOW_ALGAE, "Stow Algae"),
                    superstructure.setStateCommand(SuperstructureState.STOW, "Stow"),
                    () -> RobotState.hasAlgae()),
                Commands.runOnce(
                    () -> {
                      scoreCommand.cancel();
                      scoreCommandNoRumble.cancel();
                    })));

    // Intake Stow
    controller
        .getHID().povRight()
        .onTrue(
            intakeManager
                .setIntakeStateCommand(IntakeState.STOW)
                .asProxy()
                .alongWith(clawManager.setClawStateCommand(ClawState.IDLE).asProxy()));

    // Intake ground coral
    controller
        .leftTrigger(0.2)
        .onTrue(
            intakeManager
                .setIntakeStateCommand(IntakeState.INTAKE)
                .asProxy()
                .alongWith(
                    Commands.either(
                        Commands.none(),
                        clawManager.setClawStateCommand(ClawState.INTAKING_CORAL).asProxy(),
                        () -> RobotState.hasAlgae())));

    // ALGAE DESCORE PREP
    controller
        .x()
        .onTrue(
            Commands.either(
                new Rumble(controller, 0.25, 0.5, RumbleType.LEFT_RUMBLE)
                    .alongWith(new Rumble(controller, 0.25, 0.5, RumbleType.RIGHT_RUMBLE)),
                superstructure
                    .setStateCommand(
                        () -> robotState.getAlgaeDescoreSuperstructureState(), "Algae Descore Aim")
                    .asProxy()
                    .andThen(new WaitCommand(0.05))
                    .andThen(clawManager.setClawStateCommand(ClawState.ALGAE))
                    .asProxy(),
                claw::isCoralInClaw));

    // Score position Aim
    controller
        .y()
        .onTrue(
            Commands.either(
                new Rumble(controller, 0.25, 0.5, RumbleType.LEFT_RUMBLE)
                    .alongWith(new Rumble(controller, 0.25, 0.5, RumbleType.RIGHT_RUMBLE)),
                superstructure
                    .setStateCommand(
                        () -> robotState.getSuperstructureScoreAimState(), "Aim Scoring")
                    .onlyIf(() -> claw.isCoralInClaw() || RobotState.hasAlgae())
                    .asProxy(),
                () -> !robotState.isSafeToRaise()
                    && claw.isCoralInClaw()
                    && (robotState.getSuperstructureScoreAimState() == SuperstructureState.L4_AIM
                        || robotState.getSuperstructureScoreAimState() == SuperstructureState.L3_AIM)));

    scoreCommandNoRumble = Commands.sequence(
        new ConditionalCommand(
            new ConditionalCommand(
                clawManager.setClawStateCommand(ClawState.SCORING_L1).asProxy(),
                clawManager.setClawStateCommand(ClawState.SCORING).asProxy(),
                () -> robotState.isL1Mode()),
            clawManager.setClawStateCommand(ClawState.SCORING_ALGAE).asProxy(),
            () -> RobotState.getSuperstructureState() != null
                && RobotState.getSuperstructureState().isCoralState()),
        new ConditionalCommand(
            new WaitUntilCommand(
                () -> CoralStateTracker.getCurrentPosition() == CoralPosition.NONE)
                .withTimeout(3),
            new WaitCommand(0.3),
            () -> RobotState.getSuperstructureState().isCoralState()),
        superstructure
            .setStateCommand(() -> robotState.getFadeawayState(), "Aim fade")
            .asProxy(),
        Commands.either(
            clawManager.setClawStateCommand(ClawState.INTAKING_CORAL).asProxy(),
            clawManager.setClawStateCommand(ClawState.IDLE).asProxy(),
            () -> CoralStateTracker.hasCoral()),
        new ConditionalCommand(
            new WaitUntilCommand(() -> robotState.isSafeToStow())
                .andThen(
                    new ConditionalCommand(
                        superstructure.setStateCommand(
                            SuperstructureState.STOW, "STOW"),
                        Commands.none(),
                        () -> RobotState.getSuperstructureTargetState().isFadeawayState())
                        .asProxy()),
            Commands.none(),
            () -> RobotState.getSuperstructureState().isCoralState())
            .asProxy());

    scoreCommand = Commands.either(
        Commands.sequence(
            new ConditionalCommand(
                new ConditionalCommand(
                    clawManager.setClawStateCommand(ClawState.SCORING_L1).asProxy(),
                    clawManager.setClawStateCommand(ClawState.SCORING).asProxy(),
                    () -> robotState.isL1Mode()),
                clawManager.setClawStateCommand(ClawState.SCORING_ALGAE).asProxy(),
                () -> RobotState.getSuperstructureState() != null
                    && RobotState.getSuperstructureState().isCoralState()),
            new ConditionalCommand(
                new WaitUntilCommand(
                    () -> CoralStateTracker.getCurrentPosition() == CoralPosition.NONE)
                    .withTimeout(3),
                new WaitCommand(0.3),
                () -> RobotState.getSuperstructureState().isCoralState()),
            superstructure
                .setStateCommand(() -> robotState.getFadeawayState(), "Aim fade")
                .asProxy(),
            Commands.either(
                clawManager.setClawStateCommand(ClawState.INTAKING_CORAL).asProxy(),
                clawManager.setClawStateCommand(ClawState.IDLE).asProxy(),
                () -> CoralStateTracker.hasCoral()),
            new ConditionalCommand(
                new WaitUntilCommand(() -> robotState.isSafeToStow())
                    .andThen(
                        new ConditionalCommand(
                            superstructure.setStateCommand(
                                SuperstructureState.STOW, "STOW"),
                            Commands.none(),
                            () -> RobotState.getSuperstructureTargetState()
                                .isFadeawayState())
                            .asProxy()),
                Commands.none(),
                () -> RobotState.getSuperstructureState().isCoralState())
                .asProxy()),
        new Rumble(controller, 0.25, 0.5, RumbleType.LEFT_RUMBLE)
            .alongWith(new Rumble(controller, 0.25, 0.5, RumbleType.RIGHT_RUMBLE)),
        () -> (drive.isRobotStable()
            && RobotState.getSuperstructureState() == RobotState.getSuperstructureTargetState()
            && RobotState.getSuperstructureTargetState() == SuperstructureState.L4_AIM)
            || (RobotState.getSuperstructureTargetState().isScoringState()
                && RobotState.getSuperstructureTargetState() != SuperstructureState.L4_AIM)
            || RobotState.getSuperstructureTargetState().isAlgaeScoringState());

    // Manual spit out game piece
    controller
        .rightTrigger(0.2) // check
        .and(new Trigger(() -> RobotState.isReadyToScore() || RobotState.hasAlgae()))
        .and(controller.a())
        .onTrue(scoreCommandNoRumble);

    controller
        .rightTrigger(0.2) // check
        // .and(new Trigger(() -> RobotState.isReadyToScore()))
        .and(controller.a().negate())
        .onTrue(scoreCommand);
  }
}
