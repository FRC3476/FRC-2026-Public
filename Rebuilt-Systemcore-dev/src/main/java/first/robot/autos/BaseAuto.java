package first.robot.autos;

import java.util.Set;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;

import first.robot.RobotContainer;
import first.robot.RobotState;
import first.robot.subsystems.box.Box;
import first.robot.subsystems.box.BoxManager;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.DriveConstants.ClimbSide;
import first.robot.subsystems.shooter.Hood;
import first.robot.subsystems.shooter.ShooterManager;

public abstract class BaseAuto {
  protected Drive drive;
  protected Box box;
  protected BoxManager boxManager;
  protected Hood hood;
  protected ShooterManager shooterManager;
  protected boolean canClimb;

  public BaseAuto(RobotContainer container) {
    this.drive = container.getDrive();
    this.box = container.getBox();
    this.boxManager = container.getBoxManager();
    this.hood = container.getHood();
    this.shooterManager = container.getShooterManager();
    this.canClimb = false;
  }

  public abstract Command getAutoCommand();

  public Command getAutoClimbWithCutoffCommand(ClimbSide side, double seconds) {
    return Commands.race(Commands.waitSeconds(seconds), getAutoCommand()).andThen(boxManager.setExtend().asProxy())
        .andThen(shooterManager.stopShooting().asProxy()
            .alongWith(Commands.defer(() -> Commands.either(drive.autoClimbFromPose(side),
                drive.neutral_to_alliance_path(side)
                    .andThen(Commands.defer(() -> drive.autoClimbFromPose(side), Set.of(drive))),
                () -> RobotState.isInAllianceZone()), Set.of(drive))));
  }

  public Command getAutoClimbAfterPathCommand(ClimbSide side) {
    return getAutoCommand().alongWith(Commands.sequence(Commands.waitUntil(() -> canClimb),
        boxManager.setExtend().asProxy(), shooterManager.stopShooting().asProxy()
            .alongWith(Commands.defer(() -> drive.autoClimbFromPose(side), Set.of(drive)).asProxy())));
  }
}
