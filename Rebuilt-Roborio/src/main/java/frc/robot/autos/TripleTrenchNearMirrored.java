package frc.robot.autos;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.lib.BLine.FlippingUtil;
import frc.lib.BLine.Path;
import frc.lib.util.Util;
import frc.robot.RobotContainer;
import frc.robot.RobotState;
import frc.robot.subsystems.vision.VisionConstants;

public class TripleTrenchNearMirrored extends BaseAuto {
    Path path_1 = new Path("triple_trench_first_scoop");
    Path path_2 = new Path("triple_trench_second_scoop_near");
    Path path_3 = new Path("trench_third_scoop");
    Path path_align = new Path("bump_to_trench_align");

    public TripleTrenchNearMirrored(RobotContainer container) {
        super(container);
        path_1.mirror();
        path_2.mirror();
        path_3.mirror();
        path_align.mirror();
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
                            drive.resetOdometry(RobotState.getVisionPose(VisionConstants.visionPoseThresholdSeconds)
                                    .orElse(startPose));
                        }),
                        drive.followPathWithSOTMHubRotation(path_1, 2).withName("Path 1"),
                        Commands.deadline(Commands.waitUntil(() -> RobotState.isDoneShooting), drive.autoRotateToHub()),
                        Commands.runOnce(() -> CommandScheduler.getInstance()
                                .schedule(shooterManager.stopShooting().asProxy())),
                        drive.getPathBuilder().build(path_align),
                        Commands.waitUntil(() -> RobotState.isSafeUnderTrench),
                        drive.followPathWithSOTMHubRotation(path_2, 3.5).withName("Path 2"),
                        Commands.deadline(Commands.waitUntil(() -> RobotState.autoCutoff), drive.autoRotateToHub()),
                        box.setPushingStow(),
                        Commands.runOnce(() -> CommandScheduler.getInstance()
                                .schedule(shooterManager.stopShooting().asProxy())),
                        drive.getPathBuilder().build(path_align),
                        Commands.waitUntil(() -> RobotState.isSafeUnderTrench),
                        drive.followPath(path_3).withName("Path 3"))
                .withName("Entire sequence")
                .alongWith(Commands.waitSeconds(18).andThen(() -> RobotState.autoCutoff = true));
    }
}
