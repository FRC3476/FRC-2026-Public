package first.robot.autos;

import first.robot.subsystems.endeffector.ClawManager;

import first.lib.util.PoseUtils;
import first.lib.util.pathplanner.auto.NamedCommands;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.subsystems.endeffector.EndEffectorConstants.ClawState;
import first.robot.subsystems.intake.IntakeConstants.IntakeState;
import first.robot.field.FieldUtils;
import first.robot.RobotContainer;
import first.robot.RobotState;
import first.robot.RobotState.ScoreLevel;
import first.robot.commands.DriveToCoralCommand;
import first.robot.commands.GarageDriveToPoseAutoCommand;
import first.robot.commands.Score;
import first.robot.subsystems.drive.DriveSubsystem;
import first.robot.subsystems.endeffector.Claw;
import first.robot.subsystems.intake.IntakeManager;
import first.robot.subsystems.superstructure.CoralStateTracker;
import first.robot.subsystems.superstructure.CoralStateTracker.CoralPosition;
import first.robot.subsystems.superstructure.Superstructure;
import first.robot.subsystems.superstructure.SuperstructureState;
import first.robot.subsystems.vision.Vision;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.WaitUntilCommand;

public class NamedCommandsSetup {
  public NamedCommandsSetup(RobotContainer container, RobotState robotState) {
    Superstructure superstructure = container.getSuperStructure();
    IntakeManager intakeManager = container.getIntakeManager();
    Claw claw = container.getClaw();
    ClawManager clawManager = container.getClawManager();
    Vision vision = container.getVision();
    DriveSubsystem drive = container.getDrive();

    // ====================AUTO STARTUP COMMANDS====================
    NamedCommands.registerCommand(
        "SuperStructureStartup",
        superstructure.setStateCommand(SuperstructureState.STOW, "STOW").asProxy());

    NamedCommands.registerCommand(
        "IntakeStartup", intakeManager.setIntakeStateCommand(IntakeState.IDLE).asProxy());

    NamedCommands.registerCommand(
        "ScoreTargetStartup", // SET AS L4
        new InstantCommand(
            () -> robotState.getStoredScorePosition().setCoralScoreLevel(ScoreLevel.L4)));

    // ====================AUTO SCORING COMMANDS====================
    NamedCommands.registerCommand(
        "AimL4", superstructure.setStateCommand(SuperstructureState.L4_AIM, "L4 AIM").asProxy());

    NamedCommands.registerCommand(
        "AimL1", superstructure.setStateCommand(SuperstructureState.L1_AIM, "L1 AIM").asProxy());

    NamedCommands.registerCommand(
        "FinalLeftPoleAlign",
        new GarageDriveToPoseAutoCommand(
            container,
            () -> PoseUtils.getPerpendicularOffsetPose(
                FieldUtils.getClosestReef().leftPole.getPose(),
                DriveConstants.AUTO_ALIGN_PERPENDICULAR_OFFSET))
            .withTimeout(3.0)); // Gets X seconds to perform action

    NamedCommands.registerCommand(
        "FinalRightPoleAlign",
        new GarageDriveToPoseAutoCommand(
            container,
            () -> PoseUtils.getPerpendicularOffsetPose(
                FieldUtils.getClosestReef().rightPole.getPose(),
                DriveConstants.AUTO_ALIGN_PERPENDICULAR_OFFSET))
            .withTimeout(3.0));

    NamedCommands.registerCommand(
        "ConfirmScore", new Score(superstructure, claw, robotState, container));

    NamedCommands.registerCommand(
        "StowRobotState",
        new WaitUntilCommand(() -> robotState.isSafeToStow())
            .andThen(superstructure.setStateCommand(SuperstructureState.STOW, "STOW").asProxy()));

    // ====================AUTO INTAKE COMMANDS====================
    NamedCommands.registerCommand(
        "IntakeEnable",
        intakeManager
            .setIntakeStateCommand(IntakeState.INTAKE)
            .asProxy()
            .alongWith(clawManager.setClawStateCommand(ClawState.INTAKING_CORAL).asProxy()));

    NamedCommands.registerCommand(
        "DriveToCoral",
        new DriveToCoralCommand(drive, vision)
            .withTimeout(10.0)); // Gets X seconds to perform action

    NamedCommands.registerCommand(
        "isSuperStructureAtL4",
        new WaitUntilCommand(
            () -> RobotState.getSuperstructureState() == SuperstructureState.L4_AIM));
    // ====================AUTO CORAL TRACKER COMMANDS====================
    NamedCommands.registerCommand(
        "SeesCoral",
        new WaitUntilCommand(() -> vision.getCoralPose().isPresent())
            .withTimeout(10.0)); // Gets X seconds to perform action

    NamedCommands.registerCommand(
        "IsCoralInFeeder", new WaitUntilCommand(() -> CoralStateTracker.hasCoralAboveIntake()));

    NamedCommands.registerCommand(
        "IsCoralInEndEffector",
        new WaitUntilCommand(
            () -> CoralStateTracker.getCurrentPosition() == CoralPosition.STAGED_IN_END_EFFECTOR));

    NamedCommands.registerCommand(
        "IsCoralInRobot", new WaitUntilCommand(() -> CoralStateTracker.hasCoral()));

    // ====================PID DRIVE COMMANDS====================
    // NamedCommands.registerCommand("DriveStraightRed", new DriveToPosePIDCommand(drive, () -> new
    // Pose2d(6.043, 4.060, Rotation2d.k180deg)));
    // NamedCommands.registerCommand("DriveStraightBlue", new DriveToPosePIDCommand(PEND, PEND,
    // PEND));
  }
}
