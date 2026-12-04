package frc.robot.autos.tuning;

import frc.lib.BLine.Path;
import frc.robot.RobotContainer;
import frc.robot.subsystems.drive.Drive;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;

public class RotationalPIDTuning {
  private Drive drive;

  public RotationalPIDTuning(RobotContainer container) {
    this.drive = container.getDrive();
  }

  Path myPath = new Path("rotationalPIDTuning");

  public Command getAutoCommand() {
    return Commands.sequence(drive.getPathBuilder().build(myPath));
  }
}
