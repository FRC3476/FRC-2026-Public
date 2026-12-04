// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package first.robot;

import first.config.RobotConfig;
import first.config.RobotConfig.Subsystem;
import first.robot.subsystems.climb.ClimbConstants;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.subsystems.elevator.ElevatorConstants;
import first.robot.subsystems.endeffector.ClawManager;
import first.robot.subsystems.endeffector.EndEffectorConstants;
import first.robot.subsystems.feeder.FeederConstants;
import first.robot.subsystems.intake.IntakeConstants;
import first.robot.subsystems.superstructure.CoralSensorUpdater;

import first.config.ConfigConstants;

import first.robot.subsystems.drive.DriveConstants;
import first.lib.util.controls.streamdeck.StreamDeck;
import first.robot.subsystems.climb.ClimbConstants;
import first.robot.subsystems.elevator.ElevatorConstants;
import first.robot.subsystems.endeffector.EndEffectorConstants;
import first.robot.subsystems.feeder.FeederConstants;
import first.robot.subsystems.intake.IntakeConstants;
import first.robot.arbitrarytriggers.ArbitraryTriggers;
import first.robot.autos.AutoChooserSetup;
import first.robot.autos.NamedCommandsSetup;
import first.robot.commands.DriveCommands;
import first.robot.humancontrols.DriverControls;
import first.robot.humancontrols.ElasticTabs;
import first.robot.humancontrols.OperatorControls;
import first.robot.subsystems.climb.ClimbRoller;
import first.robot.subsystems.climb.Climber;
import first.robot.subsystems.drive.DriveIO;
import first.robot.subsystems.drive.DriveIOHardware;
import first.robot.subsystems.drive.DriveIOSim;
import first.robot.subsystems.drive.stability.DriveStability;
import first.robot.subsystems.drive.DriveSubsystem;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.endeffector.Claw;
import first.robot.subsystems.endeffector.EndEffector;
import first.robot.subsystems.feeder.Feeder;
import first.robot.subsystems.intake.IntakeManager;
import first.robot.subsystems.intake.IntakePivot;
import first.robot.subsystems.intake.IntakeRoller;
import first.robot.subsystems.led.Led;
import first.robot.subsystems.led.LedIO;
import first.robot.subsystems.led.LedIOReal;
import first.robot.subsystems.superstructure.Superstructure;
import first.robot.subsystems.vision.Vision;
import first.robot.subsystems.vision.VisionFieldPoseEstimate;
import first.robot.subsystems.vision.VisionIO;
import first.robot.subsystems.vision.VisionIOHardwareLimelight;
import first.robot.subsystems.vision.VisionIOSimPhoton;
import java.util.function.Consumer;
import org.wpilib.command2.Command;
import org.wpilib.command2.button.CommandNiDsXboxController;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a "declarative" paradigm, very
 * little robot logic should actually be handled in the {@link Robot} periodic methods (other than the scheduler calls).
 * Instead, the structure of the robot (including subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private final DriveSubsystem drive;
  private final IntakeRoller intakeRoller;
  private final IntakePivot intakePivot;
  private final Feeder feeder;
  private final EndEffector endEffector;
  private final Claw claw;
  private final Elevator elevator;
  private final Superstructure superstructure;
  private final Climber climber;
  private final ClimbRoller climbRoller;
  private final Vision vision;
  private final Led led;
  private final IntakeManager intakeManager;
  private final ClawManager clawManager;
  private final Consumer<VisionFieldPoseEstimate> visionEstimateConsumer = new Consumer<VisionFieldPoseEstimate>() {
    @Override
    public void accept(VisionFieldPoseEstimate estimate) {
      drive.addVisionMeasurement(estimate);
    }
  };

  private final RobotState robotState = new RobotState(visionEstimateConsumer, this);

  // Controller
  private final CommandNiDsXboxController controller = new CommandNiDsXboxController(0);
  private final StreamDeck streamdeck = new StreamDeck();
  // private DriverControls driverControls;
  // private OperatorControls operatorControls;
  // private ElasticTabs elasticTabs;
  // private ArbitraryTriggers arbitraryTriggers;
  // private NamedCommandsSetup namedCommands;
  private AutoChooserSetup autoChooserSetup;
  private DriveStability driveStability;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {

    RobotConfig config = ConfigConstants.ROBOT_CONFIG;
    intakeRoller = new IntakeRoller(this, IntakeConstants.kIntakeRollerConfig,
        config.isDisabled(Subsystem.INTAKE_ROLLER));
    intakePivot = new IntakePivot(this, IntakeConstants.kIntakePivotConfig, config.isDisabled(Subsystem.INTAKE_PIVOT));
    feeder = new Feeder(this, FeederConstants.kFeederConfig, config.isDisabled(Subsystem.FEEDER));
    endEffector = new EndEffector(EndEffectorConstants.kEndEffectorConfig, config.isDisabled(Subsystem.END_EFFECTOR));
    claw = new Claw(this, EndEffectorConstants.kClawConfig, config.isDisabled(Subsystem.CLAW));
    elevator = new Elevator(ElevatorConstants.kElevatorConfig, config.isDisabled(Subsystem.ELEVATOR));
    superstructure = new Superstructure(elevator, endEffector, this);
    climber = new Climber(ClimbConstants.kClimberConfig, config.isDisabled(Subsystem.CLIMBER));
    climbRoller = new ClimbRoller(ClimbConstants.kClimbRollerConfig, config.isDisabled(Subsystem.CLIMB_ROLLER));

    // Managers (state machines) run before the scheduler each loop; the coral sensors are fed to the tracker first.
    new CoralSensorUpdater(feeder, claw);
    intakeManager = new IntakeManager(this);
    clawManager = new ClawManager(this);

    switch (ConfigConstants.currentMode) {
      case REAL:
        vision = new Vision(new VisionIOHardwareLimelight(), robotState);
        led = new Led(new LedIOReal(), robotState);
        drive = new DriveSubsystem(new DriveIOHardware(robotState,
            DriveConstants.kDrivetrain.getDriveTrainConstants(), DriveConstants.kDrivetrain.getModuleConstants()),
            robotState);
        break;

      case SIM:
        vision = new Vision(new VisionIOSimPhoton(), robotState);
        led = new Led(new LedIO() {}, robotState);
        drive = new DriveSubsystem(new DriveIOSim(robotState, DriveConstants.kDrivetrain.getDriveTrainConstants(),
            DriveConstants.kDrivetrain.getModuleConstants()), robotState);
        break;

      default:
        vision = new Vision(new VisionIO() {}, robotState);
        drive = new DriveSubsystem(new DriveIO() {}, robotState);
        led = new Led(new LedIO() {}, robotState);
        break;
    }

    driveStability = new DriveStability(drive, elevator, endEffector, intakePivot);

    // ============================================================================================================================================

    // Setup named commands for auto
    // namedCommands = new NamedCommandsSetup(this, robotState);
    new NamedCommandsSetup(this, robotState);
    // Set up auto routines
    autoChooserSetup = new AutoChooserSetup();

    // Configure default commands for subsystems
    RegisterDefaultCommands();

    // Build elastic tabs for testing
    new ElasticTabs(this, robotState);

    // Configure the button bindings
    configureButtonBindings();

    // Configure arbitrary triggers
    new ArbitraryTriggers(this, controller, robotState);
  }

  private void configureButtonBindings() {
    new DriverControls(this, controller, robotState);
    new OperatorControls(this, streamdeck, robotState);
    // new TestOperatorControls(this, streamdeck, robotState);
  }

  private void RegisterDefaultCommands() {
    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            driveStability,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX() * Math.abs(controller.getRightX())));
    led.setDefaultCommand(led.ledDefault(this, robotState));
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooserSetup.getAutonomousCommand();
  }

  public Elevator getElevator() {
    return elevator;
  }

  public EndEffector getEndEffector() {
    return endEffector;
  }

  public IntakeRoller getIntakeRoller() {
    return intakeRoller;
  }

  public IntakePivot getIntakePivot() {
    return intakePivot;
  }

  public IntakeManager getIntakeManager() {
    return intakeManager;
  }

  public ClawManager getClawManager() {
    return clawManager;
  }

  public Claw getClaw() {
    return claw;
  }

  public Feeder getFeeder() {
    return feeder;
  }

  public Climber getClimber() {
    return climber;
  }

  public ClimbRoller getClimbRoller() {
    return climbRoller;
  }

  public DriveStability getDriveStability() {
    return driveStability;
  }

  public DriveSubsystem getDrive() {
    return drive;
  }

  public Superstructure getSuperStructure() {
    return superstructure;
  }

  public Vision getVision() {
    return vision;
  }

  public Led getLed() {
    return led;
  }

  public RobotState getRobotState() {
    return robotState;
  }
}
