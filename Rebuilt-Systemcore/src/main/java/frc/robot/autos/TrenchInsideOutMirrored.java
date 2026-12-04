package frc.robot.autos;

import frc.lib.BLine.FlippingUtil;
import frc.lib.BLine.Path;
import frc.lib.util.Util;
import frc.robot.RobotContainer;
import frc.robot.RobotState;
import frc.robot.subsystems.vision.VisionConstants;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.InstantCommand;
import org.wpilib.math.geometry.Pose2d;

public class TrenchInsideOutMirrored extends BaseAuto {
  Path path_1 = new Path("triple_trench_first_scoop");
  Path path_2 = new Path("only_trench_second_scoop");
  Path path_3 = new Path("trench_third_scoop");
  Path path_align = new Path("bump_to_trench_align");

  public TrenchInsideOutMirrored(RobotContainer container) {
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
            new InstantCommand(
                () -> {
                  Pose2d startPose = path_1.getStartPose();
                  if (Util.isRedSide()) {
                    startPose = FlippingUtil.flipFieldPose(startPose);
                  }
                  drive.resetOdometry(
                      RobotState.getVisionPose(VisionConstants.visionPoseThresholdSeconds)
                          .orElse(startPose));
                }),
            drive.followPathWithSOTMHubRotation(path_1, 2).withName("Path 1"),
            Commands.deadline(
                Commands.waitUntil(() -> RobotState.isDoneShooting), drive.autoRotateToHub()),
            Commands.runOnce(
                () ->
                    CommandScheduler.getInstance()
                        .schedule(shooterManager.stopShooting().asProxy())),
            drive.getPathBuilder().build(path_align),
            Commands.waitUntil(() -> RobotState.isSafeUnderTrench),
            drive.followPathWithSOTMHubRotation(path_2, 3.5).withName("Path 2"),
            Commands.deadline(
                Commands.waitUntil(() -> RobotState.autoCutoff), drive.autoRotateToHub()),
            box.setPushingStow(),
            Commands.runOnce(
                () ->
                    CommandScheduler.getInstance()
                        .schedule(shooterManager.stopShooting().asProxy())),
            drive.getPathBuilder().build(path_align),
            Commands.waitUntil(() -> RobotState.isSafeUnderTrench),
            drive.followPath(path_3).withName("Path 3"))
        .withName("Entire sequence");
  }
}
