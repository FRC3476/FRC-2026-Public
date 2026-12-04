package first.robot.gameutil;

import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;

import first.robot.RobotState;

public class FieldUtils {
  public static Alliance getAlliance() {
    return MatchState.getAlliance().orElse(Alliance.BLUE);
  }

  public static boolean isBlueAlliance() {
    return FieldUtils.getAlliance() == Alliance.BLUE;
  }

  public static boolean isRedAlliance() {
    return FieldUtils.getAlliance() == Alliance.RED;
  }

  public static double getFlipped() {
    return FieldUtils.isRedAlliance() ? -1 : 1;
  }

  public static boolean isOnAllianceSide() {
    double robotX = RobotState.getGlobalPose().getTranslation().getX();
    if (FieldUtils.isBlueAlliance()) {
      return robotX < FieldConstants.fieldLengthMeters / 2;
    } else {
      return robotX > FieldConstants.fieldLengthMeters / 2;
    }
  }

  public static boolean isOnRedSide() {
    double robotX = RobotState.getGlobalPose().getTranslation().getX();
    return robotX > FieldConstants.fieldLengthMeters / 2;
  }

  public static boolean isOnBlueSide() {
    double robotX = RobotState.getGlobalPose().getTranslation().getX();
    return robotX < FieldConstants.fieldLengthMeters / 2;
  }

  public static boolean isInsideField(Pose2d pose) {
    return isInsideField(pose, 0.0);
  }

  public static boolean isInsideField(Pose2d pose, double bufferMeters) {
    return pose.getX() >= bufferMeters && pose.getX() <= FieldConstants.fieldLengthMeters - bufferMeters
        && pose.getY() >= bufferMeters && pose.getY() <= FieldConstants.fieldWidthMeters - bufferMeters;
  }
}
