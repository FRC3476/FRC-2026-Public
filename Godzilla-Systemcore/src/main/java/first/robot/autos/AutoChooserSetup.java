package first.robot.autos;

import first.lib.util.pathplanner.auto.AutoBuilder;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.wpilib.command2.Command;

public class AutoChooserSetup {

  // Dashboard inputs
  private final LoggedNetworkChooser<Command> autoChooser;

  public AutoChooserSetup() {

    autoChooser = AutoBuilder.buildAutoChooser("/SmartDashboard/Auto Choices");

    // Set up SysId routines
    // autoChooser.addOption(
    // "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    // autoChooser.addOption(
    // "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    // autoChooser.addOption(
    // "Drive Slip Current Characterization (Wall Test)",
    // DriveCommands.slipCurrentCharacterization(drive));
    // autoChooser.addOption(
    // "Drive SysId (Quasistatic Forward)",
    // drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    // autoChooser.addOption(
    // "Drive SysId (Quasistatic Reverse)",
    // drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    // autoChooser.addOption(
    // "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    // autoChooser.addOption(
    // "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));

    // autoChooser.addOption("Drivetrain Test", new DrivetrainTest(drive));
  }

  public Command getAutonomousCommand() {
    return autoChooser.get();
  }
}
