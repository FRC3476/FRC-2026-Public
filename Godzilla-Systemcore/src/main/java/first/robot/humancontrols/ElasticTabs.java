package first.robot.humancontrols;

import first.robot.subsystems.endeffector.ClawManager;

import first.robot.subsystems.endeffector.EndEffectorConstants;
import first.lib.util.controls.elasticbutton.ElasticTab;
import first.lib.util.PoseUtils;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.subsystems.endeffector.EndEffectorConstants.ClawState;
import first.robot.subsystems.intake.IntakeConstants.IntakeState;
import first.robot.subsystems.led.LedConstants.LedStrip;
import first.robot.field.FieldUtils;
import first.robot.RobotContainer;
import first.robot.RobotState;
import first.robot.commands.DriveCommands;
import first.robot.commands.DriveToCoralCommand;
import first.robot.commands.DriveToPosePIDCommand;
import first.robot.subsystems.climb.ClimbRoller;
import first.robot.subsystems.climb.Climber;
import first.robot.subsystems.drive.DriveSubsystem;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.endeffector.Claw;
import first.robot.subsystems.endeffector.EndEffector;
import first.robot.subsystems.feeder.Feeder;
import first.robot.subsystems.intake.IntakeManager;
import first.robot.subsystems.intake.IntakePivot;
import first.robot.subsystems.intake.IntakeRoller;
import first.robot.subsystems.led.COColor;
import first.robot.subsystems.led.Led;
import first.robot.subsystems.superstructure.Superstructure;
import first.robot.subsystems.superstructure.SuperstructureState;
import first.robot.subsystems.vision.Vision;
import java.util.HashMap;
import java.util.Map;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.WaitCommand;
import org.wpilib.math.geometry.Pose2d;

public class ElasticTabs {
  private final RobotContainer container;
  private final Elevator elevator;
  private final DriveSubsystem drive;
  private final Superstructure superstructure;
  private final IntakeRoller intakeRoller;
  private final IntakePivot intakePivot;
  private final IntakeManager intakeManager;
  private final Feeder feeder;
  private final Climber climber;
  private final ClimbRoller climbRoller;
  private final RobotState robotState;
  private final EndEffector endEffector;
  private final Claw claw;
  private final ClawManager clawManager;
  private final Led led;
  private final Vision vision;
  private final Map<String, ElasticTab> elasticTabMap = new HashMap<>();

  public ElasticTabs(RobotContainer container, RobotState robotState) {
    this.container = container;
    this.robotState = robotState;
    drive = container.getDrive();
    superstructure = container.getSuperStructure();
    elevator = container.getElevator();
    intakeRoller = container.getIntakeRoller();
    intakePivot = container.getIntakePivot();
    intakeManager = container.getIntakeManager();
    feeder = container.getFeeder();
    climber = container.getClimber();
    climbRoller = container.getClimbRoller();
    endEffector = container.getEndEffector();
    claw = container.getClaw();
    clawManager = container.getClawManager();
    led = container.getLed();
    vision = container.getVision();
    buildElasticTabs();
  }

  private void buildElasticTabs() {
    buildIntakeTab();
    buildEndEffectorTab();
    buildElevatorTab();
    buildSuperstructureTab();
    buildClimberTab();
    buildDriveTab();
    buildLedTab();
    buildTestTab();
  }

  private void buildIntakeTab() {
    String key = "Intake";
    ElasticTab tab = new ElasticTab(key);
    elasticTabMap.put(key, tab);

    // Configure the while-held behavior
    tab.addButton("Roller Forward (While Held)")
        .setupWhileHeldCommand(intakeRoller.intakeFWDCommand(), intakeRoller.intakeSTOPCommand());
    tab.addButton("Roller Reverse (While Held)")
        .setupWhileHeldCommand(intakeRoller.intakeRVSCommand(), intakeRoller.intakeSTOPCommand());
    tab.addButton("Pivot Up (While Held)")
        .setupWhileHeldCommand(intakePivot.pivotManualTestForward(), intakePivot.pivotStop());
    tab.addButton("Pivot Down (While Held)")
        .setupWhileHeldCommand(intakePivot.pivotManualTestReverse(), intakePivot.pivotStop());
    tab.addButton("Feeder In (While Held)")
        .setupWhileHeldCommand(feeder.feederFWD(), feeder.feederSTOP());
    tab.addButton("Feeder Out (While Held)")
        .setupWhileHeldCommand(feeder.feederRVS(), feeder.feederSTOP());

    tab.addButton("Pivot Up (When Pressed)").setupOnPressCommand(intakePivot.setPivotUpCommand());
    tab.addButton("Pivot Intake Position (When Pressed)")
        .setupOnPressCommand(intakePivot.setPivotDownCommand());
    tab.addButton("Pivot Scoring Position (When Pressed)")
        .setupOnPressCommand(intakePivot.setPivotScoringCommand());
    tab.addButton("Pivot Zero Position (When Pressed)")
        .setupOnPressCommandIgnoringDisabled(intakePivot.zeroPivotAtPivotUp());

    // Configure intake state button triggers
    tab.addButton("STOW (When Pressed)")
        .setupOnPressCommand(intakeManager.setIntakeStateCommand(IntakeState.STOW));
    tab.addButton("Intake (When Pressed)")
        .setupOnPressCommand(intakeManager.setIntakeStateCommand(IntakeState.INTAKE));
    tab.addButton("Reject Coral (When Pressed)")
        .setupOnPressCommand(intakeManager.setIntakeStateCommand(IntakeState.REJECT_CORAL));
    tab.addButton("Idle (When Pressed)")
        .setupOnPressCommand(intakeManager.setIntakeStateCommand(IntakeState.IDLE));
    tab.addButton("Hand Off (When Pressed)")
        .setupOnPressCommand(intakeManager.setIntakeStateCommand(IntakeState.HAND_OFF));
    tab.addButton("Scoring (When Pressed)")
        .setupOnPressCommand(intakeManager.setIntakeStateCommand(IntakeState.SCORING));
    tab.addButton("Scoring Prep (When Pressed)")
        .setupOnPressCommand(intakeManager.setIntakeStateCommand(IntakeState.SCORING_PREP));
    tab.addButton("Manual Control (When Pressed)")
        .setupOnPressCommand(intakeManager.setIntakeStateCommand(IntakeState.NONE));
  }

  private void buildEndEffectorTab() {
    // Get the NetworkTable for the EndEffector tab
    String key = "EndEffector";
    ElasticTab tab = new ElasticTab(key);
    elasticTabMap.put(key, tab);

    // Configure the while-held behavior
    tab.addButton("Roller Forward (While Held)")
        .setupWhileHeldCommand(claw.rollerFWD(), claw.rollerSTOP());
    tab.addButton("Roller Reverse (While Held)")
        .setupWhileHeldCommand(claw.rollerRVS(), claw.rollerSTOP());
    tab.addButton("Roller Hold (While Held)")
        .setupWhileHeldCommand(claw.holdAlgae(), claw.holdAlgae());
    tab.addButton("Pivot Up (While Held)")
        .setupWhileHeldCommand(endEffector.pivotUP(), endEffector.pivotSTOP());
    tab.addButton("Pivot Down (While Held)")
        .setupWhileHeldCommand(endEffector.pivotDOWN(), endEffector.pivotSTOP());

    tab.addButton("Claw Score").setupOnPressCommand(clawManager.setClawStateCommand(ClawState.SCORING));
    tab.addButton("Claw Score L1")
        .setupOnPressCommand(clawManager.setClawStateCommand(ClawState.SCORING_L1));
    tab.addButton("Claw Algae Hold").setupOnPressCommand(clawManager.setClawStateCommand(ClawState.ALGAE));
    tab.addButton("Claw None").setupOnPressCommand(clawManager.setClawStateCommand(ClawState.NONE));
    tab.addButton("Pivot Safe Up (When Pressed)")
        .setupOnPressCommand(
            endEffector.rotatePivotCommand(() -> EndEffectorConstants.MAX_ANGLE_RADIANS));
    tab.addButton("Pivot Fully Up (When Pressed)")
        .setupOnPressCommand(
            endEffector.rotatePivotCommand(
                () -> EndEffectorConstants.MAX_SAFE_ANGLE_RADIANS));
    tab.addButton("Pivot Safe Down (When Pressed)")
        .setupOnPressCommand(
            endEffector.rotatePivotCommand(
                () -> EndEffectorConstants.MIN_SAFE_ANGLE_RADIANS));
    tab.addButton("Pivot Fully Down (When Pressed)")
        .setupOnPressCommand(
            endEffector.rotatePivotCommand(() -> EndEffectorConstants.MIN_ANGLE_RADIANS));
    tab.addButton("Pivot Middle (When Pressed)")
        .setupOnPressCommand(
            endEffector.rotatePivotCommand(
                () -> (EndEffectorConstants.MIN_SAFE_ANGLE_RADIANS
                    + EndEffectorConstants.MAX_SAFE_ANGLE_RADIANS)
                    / 2));
    tab.addButton("Pivot Zero (When Pressed)")
        .setupOnPressCommandIgnoringDisabled(endEffector.setPivotZero());
  }

  private void buildElevatorTab() {
    String key = "Elevator";
    ElasticTab tab = new ElasticTab(key);
    elasticTabMap.put(key, tab);

    // Configure the while-held behavior
    tab.addButton("Elevator Up (While Held)")
        .setupWhileHeldCommand(elevator.elevatorUP(), elevator.elevatorSTOP());
    tab.addButton("Elevator Down (While Held)")
        .setupWhileHeldCommand(elevator.elevatorDWN(), elevator.elevatorSTOP());

    tab.addButton("Elevator L2 (When Pressed)")
        .setupOnPressCommand(
            elevator.setTargetPositionCommand(
                () -> SuperstructureState.L2_AIM.getElevatorHeight()));
    tab.addButton("Elevator L3 (When Pressed)")
        .setupOnPressCommand(
            elevator.setTargetPositionCommand(
                () -> SuperstructureState.L3_AIM.getElevatorHeight()));
    tab.addButton("Elevator L4 (When Pressed)")
        .setupOnPressCommand(
            elevator.setTargetPositionCommand(
                () -> SuperstructureState.L4_AIM.getElevatorHeight()));
    tab.addButton("Elevator Down Pos (When Pressed)")
        .setupOnPressCommand(
            elevator.setTargetPositionCommand(() -> SuperstructureState.STOW.getElevatorHeight()));
    tab.addButton("Zero the Elevator (When Pressed)")
        .setupOnPressCommandIgnoringDisabled(elevator.manualSetElevatorZero());
  }

  private void buildSuperstructureTab() {
    String key = "Superstructure";
    ElasticTab tab = new ElasticTab(key);
    elasticTabMap.put(key, tab);

    // Wire triggers to superstructure state commands
    tab.addButton("STOW")
        .setupOnPressCommand(
            superstructure.setStateCommand(SuperstructureState.STOW, "Elastic Set STOW"));
    tab.addButton("STOW_CORAL")
        .setupOnPressCommand(
            superstructure.setStateCommand(
                SuperstructureState.STOW_CORAL, "Elastic Set STOW_CORAL"));
    tab.addButton("STOW_ALGAE")
        .setupOnPressCommand(
            superstructure.setStateCommand(
                SuperstructureState.STOW_ALGAE, "Elastic Set STOW_ALGAE"));
    tab.addButton("INTAKE_CORAL")
        .setupOnPressCommand(
            superstructure.setStateCommand(
                SuperstructureState.INTAKE_CORAL, "Elastic Set INTAKE_CORAL"));
    tab.addButton("INTAKE_CORAL_L1")
        .setupOnPressCommand(
            superstructure.setStateCommand(
                SuperstructureState.INTAKE_CORAL_L1, "Elastic Set INTAKE_CORAL_L1"));
    tab.addButton("FEED")
        .setupOnPressCommand(
            superstructure.setStateCommand(SuperstructureState.FEED, "Elastic Set FEED"));
    tab.addButton("L1_FADEAWAY")
        .setupOnPressCommand(
            superstructure.setStateCommand(
                SuperstructureState.L1_FADEAWAY, "Elastic Set L1_FADEAWAY"));
    tab.addButton("L2_FADEAWAY")
        .setupOnPressCommand(
            superstructure.setStateCommand(
                SuperstructureState.L2_FADEAWAY, "Elastic Set L2_FADEAWAY"));
    tab.addButton("L3_FADEAWAY")
        .setupOnPressCommand(
            superstructure.setStateCommand(
                SuperstructureState.L3_FADEAWAY, "Elastic Set L3_FADEAWAY"));
    tab.addButton("L4_FADEAWAY")
        .setupOnPressCommand(
            superstructure.setStateCommand(
                SuperstructureState.L4_FADEAWAY, "Elastic Set L4_FADEAWAY"));
    tab.addButton("L1_AIM")
        .setupOnPressCommand(
            superstructure.setStateCommand(SuperstructureState.L1_AIM, "Elastic Set L1_AIM"));
    tab.addButton("L2_AIM")
        .setupOnPressCommand(
            superstructure.setStateCommand(SuperstructureState.L2_AIM, "Elastic Set L2_AIM"));
    tab.addButton("L3_AIM")
        .setupOnPressCommand(
            superstructure.setStateCommand(SuperstructureState.L3_AIM, "Elastic Set L3_AIM"));
    tab.addButton("L4_AIM")
        .setupOnPressCommand(
            superstructure.setStateCommand(SuperstructureState.L4_AIM, "Elastic Set L4_AIM"));
    tab.addButton("L2_AWAY_FROM_REEF")
        .setupOnPressCommand(
            superstructure.setStateCommand(
                SuperstructureState.L2_AWAY_FROM_REEF, "Elastic Set L2_AWAY_FROM_REEF"));
    tab.addButton("L3_AWAY_FROM_REEF")
        .setupOnPressCommand(
            superstructure.setStateCommand(
                SuperstructureState.L3_AWAY_FROM_REEF, "Elastic Set L3_AWAY_FROM_REEF"));
    tab.addButton("L4_AWAY_FROM_REEF")
        .setupOnPressCommand(
            superstructure.setStateCommand(
                SuperstructureState.L4_AWAY_FROM_REEF, "Elastic Set L4_AWAY_FROM_REEF"));
    tab.addButton("ALGAE_HIGH_INTAKE")
        .setupOnPressCommand(
            superstructure.setStateCommand(
                SuperstructureState.ALGAE_HIGH_INTAKE, "Elastic Set ALGAE_HIGH_INTAKE"));
    tab.addButton("ALGAE_LOW_INTAKE")
        .setupOnPressCommand(
            superstructure.setStateCommand(
                SuperstructureState.ALGAE_LOW_INTAKE, "Elastic Set ALGAE_LOW_INTAKE"));
    tab.addButton("PROCESSOR_AIM")
        .setupOnPressCommand(
            superstructure.setStateCommand(
                SuperstructureState.PROCESSOR_AIM, "Elastic Set PROCESSOR_AIM"));
    tab.addButton("BARGE_AIM_CENTER")
        .setupOnPressCommand(
            superstructure.setStateCommand(
                SuperstructureState.BARGE_AIM_CENTER, "Elastic Set BARGE_AIM_CENTER"));
    tab.addButton("BARGE_AIM_BACKWARD")
        .setupOnPressCommand(
            superstructure.setStateCommand(
                SuperstructureState.BARGE_AIM_BACKWARD, "Elastic Set BARGE_AIM_BACKWARD"));
    tab.addButton("BARGE_AIM_FORWARD")
        .setupOnPressCommand(
            superstructure.setStateCommand(
                SuperstructureState.BARGE_AIM_FORWARD, "Elastic Set BARGE_AIM_FORWARD"));
  }

  private void buildDriveTab() {
    String key = "Drive";
    ElasticTab tab = new ElasticTab(key);
    elasticTabMap.put(key, tab);

    // tab.addButton("Characterize
    // Feedforward").setupWhileHeldCommand(DriveCommands.feedforwardCharacterization(drive));
    // tab.addButton("Characterize Slip Current").setupWhileHeldCommand(
    // Commands.print("running slip current test")
    // .andThen(DriveCommands.slipCurrentCharacterization(drive)));
    tab.addButton("Characterize Wheel Radius")
        .setupWhileHeldCommand(DriveCommands.wheelRadiusCharacterization(drive));
    // tab.addButton("Drive Stop X").setupOnPressCommand(
    // Commands.runOnce(drive::stopWithX, drive));
    // tab.addButton("Drive Forward").setupWhileHeldCommand(
    // Commands.run(() -> drive.runVelocity(new ChassisVelocities(1, 0.0, 0.0))));
    // tab.addButton("Drive Turn Clockwise").setupWhileHeldCommand(
    // Commands.run(() -> drive.runVelocity(new ChassisVelocities(0.0, 0.0, 1))));

    tab.addButton("Drive to Coral Pose")
        .setupWhileHeldCommand(new DriveToCoralCommand(drive, vision));
    /*
     * new PathfindToPoseCommand( drive, () -> PoseUtils.getPerpendicularOffsetPose(
     * FieldConstants.redReefCD.rightPole.getPose(), 0.65)));
     */

    // FieldUtils.getClosestReefPole().getPose(), 0.65)));

    tab.addButton("Auto Align to Closest Pole")
        .setupWhileHeldCommand(
            new DriveToPosePIDCommand(
                drive,
                () -> {
                  Pose2d targetPose;
                  switch (robotState.getStoredScorePosition().getCoralBranch()) {
                    case LEFT:
                      targetPose = FieldUtils.getClosestReef().leftPole.getPose();
                    case RIGHT:
                      targetPose = FieldUtils.getClosestReef().rightPole.getPose();
                    default:
                      targetPose = FieldUtils.getClosestReefPole().getPose();
                  }
                  return PoseUtils.getPerpendicularOffsetPose(
                      targetPose, DriveConstants.AUTO_ALIGN_PERPENDICULAR_OFFSET);
                }));

    tab.addButton("Reset Pose To Vision")
        .setupOnPressCommand(
            Commands.runOnce(
                () -> {
                  drive.resetOdometry(RobotState.getVisionPose());
                },
                drive));
  }

  private void buildClimberTab() {
    String key = "Climber";
    ElasticTab tab = new ElasticTab(key);
    elasticTabMap.put(key, tab);

    tab.addButton("Climber Out (While Held)")
        .setupWhileHeldCommand(climber.climbVoltOut(), climber.climbSTOP());
    tab.addButton("Climber Deploy (When Pressed)").setupOnPressCommand(climber.climbDeploy());
    tab.addButton("Climber Full Deploy (When Pressed)")
        .setupOnPressCommand(
            Commands.runOnce(() -> climbRoller.setClimbing(true))
                .andThen(
                    climbRoller
                        .holdCage()
                        .alongWith(intakeManager.setIntakeStateCommand(IntakeState.IDLE))
                        .alongWith(
                            superstructure.setStateCommand(SuperstructureState.CLIMB, "Climb")))
                .andThen(new WaitCommand(0.25))
                .andThen(climber.climbDeploy())
                .withName("climbDeployButton"));
    tab.addButton("Climber Climb (When Pressed)").setupOnPressCommand(climber.climbClimb());
    tab.addButton("Run Climb Rollers (When Pressed)")
        .setupWhileHeldCommand(climbRoller.holdCage(), climbRoller.rollerSTOP());
  }

  private void buildLedTab() {
    String key = "Led";
    ElasticTab tab = new ElasticTab(key);
    elasticTabMap.put(key, tab);

    tab.addButton("Solid Red")
        .setupOnPressCommandIgnoringDisabled(led.commandSolidColor(COColor.kRed));
    tab.addButton("Right Red")
        .setupOnPressCommandIgnoringDisabled(led.commandSolidColor(COColor.kRed, LedStrip.RIGHT));
    tab.addButton("Left Yellow")
        .setupOnPressCommandIgnoringDisabled(led.commandSolidColor(COColor.kYellow, LedStrip.LEFT));
    tab.addButton("Right Red Left Yellow")
        .setupOnPressCommandIgnoringDisabled(
            led.commandSolidColor(COColor.kRed, LedStrip.RIGHT)
                .andThen(led.commandSolidColor(COColor.kYellow, LedStrip.LEFT)));
    tab.addButton("Solid Orange").setupOnPressCommandIgnoringDisabled(led.commandSetOrange());
    tab.addButton("Solid Teal").setupOnPressCommandIgnoringDisabled(led.commandSetTeal());
    tab.addButton("Blink Red")
        .setupOnPressCommandIgnoringDisabled(led.commandBlinkingState(COColor.kRed, 0.5));
    tab.addButton("Fire").setupOnPressCommandIgnoringDisabled(led.commandFire());
    tab.addButton("Rainbow").setupOnPressCommandIgnoringDisabled(led.commandRainbow());
    tab.addButton("ColorflowCO").setupOnPressCommandIgnoringDisabled(led.commandColorflowCO());
    tab.addButton("Off").setupOnPressCommandIgnoringDisabled(led.commandOff());
    tab.addButton("Half Orange")
        .setupOnPressCommandIgnoringDisabled(
            led.commandPercentageFull(() -> 0.5, COColor.kCOOrangeLed));
    tab.addButton("Partial Orange")
        .setupOnPressCommandIgnoringDisabled(
            led.commandSolidColorNumLeds(COColor.kCOOrangeLed, led::getLedsOn));
    tab.addButton("Larson Blue")
        .setupOnPressCommandIgnoringDisabled(led.commandLarson(COColor.kBlue));
    tab.addButton("Larson Red")
        .setupOnPressCommandIgnoringDisabled(led.commandLarson(COColor.kRed));
    tab.addButton("Twinkle Off Blue")
        .setupOnPressCommandIgnoringDisabled(led.commandTwinkle(COColor.kBlue, true));
    tab.addButton("Twinkle Off Red")
        .setupOnPressCommandIgnoringDisabled(led.commandTwinkle(COColor.kRed, true));
    tab.addButton("Twinkle Blue")
        .setupOnPressCommandIgnoringDisabled(led.commandTwinkle(COColor.kBlue, false));
    tab.addButton("Twinkle Red")
        .setupOnPressCommandIgnoringDisabled(led.commandTwinkle(COColor.kRed, false));
  }

  private void buildTestTab() {
    String key = "Test";
    ElasticTab tab = new ElasticTab(key);
    elasticTabMap.put(key, tab);

    Command dejamCommand = intakeManager
        .setIntakeStateCommand(IntakeState.REJECT_CORAL)
        .andThen(new WaitCommand(0.2))
        .andThen(intakeManager.setIntakeStateCommand(IntakeState.INTAKE));

    tab.addButton("Dejam Mode").setupOnPressCommand(dejamCommand);
  }
}
