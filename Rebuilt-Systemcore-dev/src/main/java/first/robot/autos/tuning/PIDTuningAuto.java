package first.robot.autos.tuning;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;

import first.lib.BLine.Path;
import first.robot.RobotContainer;
import first.robot.subsystems.drive.Drive;

public class PIDTuningAuto {
  private Drive drive;

  public PIDTuningAuto(RobotContainer container) {
    this.drive = container.getDrive();
  }

  Path myPath = new Path("TranslationPIDTuning");

  public Command getAutoCommand() {
    return Commands.sequence(drive.getPathBuilder().build(myPath));
  }
}
