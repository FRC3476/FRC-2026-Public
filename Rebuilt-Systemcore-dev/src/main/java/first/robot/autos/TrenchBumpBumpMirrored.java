package first.robot.autos;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.InstantCommand;
import org.wpilib.math.geometry.Pose2d;

import first.lib.BLine.FlippingUtil;
import first.lib.BLine.Path;
import first.robot.RobotContainer;
import first.robot.RobotState;
import first.robot.gameutil.FieldUtils;
import first.robot.subsystems.vision.VisionConstants;

public class TrenchBumpBumpMirrored extends BaseAuto {
  Path path_1 = new Path("trench_first_scoop");
  Path path_2 = new Path("2ndtrenchLower");
  Path path_3 = new Path("trench_third_scoop_bump");

  public TrenchBumpBumpMirrored(RobotContainer container) {
    super(container);
    path_1.mirror();
    path_2.mirror();
    path_3.mirror();
  }

  public Command getAutoCommand() {
    RobotState.isDoneShooting = false;
    return Commands.sequence(new InstantCommand(() -> {
      Pose2d startPose = path_1.getStartPose();
      if (FieldUtils.isRedAlliance()) {
        startPose = FlippingUtil.flipFieldPose(startPose);
      }
      drive.resetOdometry(RobotState.getVisionPose(VisionConstants.visionPoseThresholdSeconds).orElse(startPose));
    }), drive.followPathWithSOTMHubRotation(path_1, 1).withName("Path 1"),
        Commands.deadline(Commands.waitUntil(() -> RobotState.isDoneShooting), drive.autoRotateToHub()),
        drive.followPathWithSOTMHubRotation(path_2, 1).withName("Path 2"),
        Commands.deadline(Commands.waitSeconds(3), drive.autoRotateToHub()),
        drive.followPathWithSOTMHubRotation(path_3, 0.1).withName("Path 3")).withName("Entire sequence");
  }
}
