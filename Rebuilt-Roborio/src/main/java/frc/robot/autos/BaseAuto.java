package frc.robot.autos;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.RobotContainer;
import frc.robot.RobotState;
import frc.robot.subsystems.box.Box;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants.ClimbSide;
import frc.robot.subsystems.shooter.Hood;
import frc.robot.subsystems.shooter.ShooterManager;
import java.util.Set;

public abstract class BaseAuto {
    protected Drive drive;
    protected Box box;
    protected Hood hood;
    protected ShooterManager shooterManager;
    protected boolean canClimb;

    public BaseAuto(RobotContainer container) {
        this.drive = container.getDrive();
        this.box = container.getBox();
        this.hood = container.getHood();
        this.shooterManager = container.getShooterManager();
        this.canClimb = false;
    }

    public abstract Command getAutoCommand();

    public Command getAutoClimbWithCutoffCommand(ClimbSide side, double seconds) {
        return Commands.race(Commands.waitSeconds(seconds), getAutoCommand())
                .andThen(box.setExtend().asProxy())
                .andThen(shooterManager
                        .stopShooting()
                        .asProxy()
                        .alongWith(Commands.defer(
                                () -> Commands.either(
                                        drive.autoClimbFromPose(side),
                                        drive.neutral_to_alliance_path(side)
                                                .andThen(Commands.defer(
                                                        () -> drive.autoClimbFromPose(side), Set.of(drive))),
                                        () -> RobotState.isInAllianceZone()),
                                Set.of(drive))));
    }

    public Command getAutoClimbAfterPathCommand(ClimbSide side) {
        return getAutoCommand()
                .alongWith(Commands.sequence(
                        Commands.waitUntil(() -> canClimb),
                        box.setExtend().asProxy(),
                        shooterManager
                                .stopShooting()
                                .asProxy()
                                .alongWith(Commands.defer(() -> drive.autoClimbFromPose(side), Set.of(drive))
                                        .asProxy())));
    }
}
