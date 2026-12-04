package first.robot.autos;

import java.util.Set;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.InstantCommand;
import org.wpilib.math.geometry.Pose2d;

import first.lib.BLine.FlippingUtil;
import first.lib.BLine.Path;
import first.robot.RobotContainer;
import first.robot.RobotState;
import first.robot.gameutil.FieldUtils;
import first.robot.subsystems.drive.DriveConstants.ClimbSide;
import first.robot.subsystems.vision.VisionConstants;

public class TrenchClimb extends BaseAuto {

  Path path_1 = new Path("trench_first_scoop");
  Path path_2 = new Path("trench_second_scoop_climb_LEFT");

  public TrenchClimb(RobotContainer container) {
    super(container);
  }

  @Override
  public Command getAutoCommand() {
    RobotState.isDoneShooting = false;
    return Commands.sequence(new InstantCommand(() -> {
      Pose2d startPose = path_1.getStartPose();
      if (FieldUtils.isRedAlliance()) {
        startPose = FlippingUtil.flipFieldPose(startPose);
      }
      // startPose = FlippingUtil.mirrorFieldPose(startPose);
      drive.resetOdometry(RobotState.getVisionPose(VisionConstants.visionPoseThresholdSeconds).orElse(startPose));
    }), drive.followPathWithSOTMHubRotation(path_1, 2).withName("Path 1"),
        Commands.deadline(Commands.waitUntil(() -> RobotState.isDoneShooting), drive.autoRotateToHub()),
        drive.followPathWithSOTMHubRotation(path_2, 3.5).withName("Path 2"),
        Commands.deadline(Commands.waitSeconds(3), drive.autoRotateToHub()), boxManager.setExtend(),
        shooterManager.stopShooting().asProxy()
            .alongWith(Commands.defer(() -> drive.autoClimbFromPose(ClimbSide.LEFT), Set.of(drive))))
        .withName("Entire sequence");
  }
}
