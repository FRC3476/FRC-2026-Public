package frc.robot.autos;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.lib.BLine.FlippingUtil;
import frc.lib.BLine.Path;
import frc.lib.util.Util;
import frc.robot.RobotContainer;
import frc.robot.RobotState;
import frc.robot.subsystems.drive.DriveConstants.ClimbSide;
import frc.robot.subsystems.vision.VisionConstants;
import java.util.Set;

public class TrenchClimb extends BaseAuto {

    Path path_1 = new Path("trench_first_scoop");
    Path path_2 = new Path("trench_second_scoop_climb_LEFT");

    public TrenchClimb(RobotContainer container) {
        super(container);
    }

    @Override
    public Command getAutoCommand() {
        RobotState.isDoneShooting = false;
        return Commands.sequence(
                        new InstantCommand(() -> {
                            Pose2d startPose = path_1.getStartPose();
                            if (Util.isRedSide()) {
                                startPose = FlippingUtil.flipFieldPose(startPose);
                            }
                            // startPose = FlippingUtil.mirrorFieldPose(startPose);
                            drive.resetOdometry(RobotState.getVisionPose(VisionConstants.visionPoseThresholdSeconds)
                                    .orElse(startPose));
                        }),
                        drive.followPathWithSOTMHubRotation(path_1, 2).withName("Path 1"),
                        Commands.deadline(Commands.waitUntil(() -> RobotState.isDoneShooting), drive.autoRotateToHub()),
                        drive.followPathWithSOTMHubRotation(path_2, 3.5).withName("Path 2"),
                        Commands.deadline(Commands.waitSeconds(3), drive.autoRotateToHub()),
                        box.setExtend(),
                        shooterManager
                                .stopShooting()
                                .asProxy()
                                .alongWith(
                                        Commands.defer(() -> drive.autoClimbFromPose(ClimbSide.LEFT), Set.of(drive))))
                .withName("Entire sequence");
    }
}
