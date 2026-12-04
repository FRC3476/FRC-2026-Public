package first.robot.autos.tuning;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;

import first.lib.BLine.Path;
import first.robot.RobotContainer;
import first.robot.subsystems.drive.Drive;

public class CrossPIDTuning {
  private Drive drive;

  public CrossPIDTuning(RobotContainer container) {
    this.drive = container.getDrive();
  }

  Path myPath = new Path("crosstrack_Tuning");

  public Command getAutoCommand() {
    return Commands.sequence(drive.getPathBuilder().build(myPath));
  }
}
