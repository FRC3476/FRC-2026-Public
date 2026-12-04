package first.lib.util;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

public class PoseUtils {
  public static Pose2d getParallelOffsetPose(Pose2d pose, double offsetMeters) {
    Translation2d offsetTranslation = pose.getTranslation()
        .plus(
            new Translation2d(
                // Add 90 degrees to all trig functions
                // so it is offset parallel to the face of the tag
                -offsetMeters * pose.getRotation().getSin(),
                offsetMeters * pose.getRotation().getCos()));

    return new Pose2d(offsetTranslation, pose.getRotation());

    // But this way simpler to reason about & understand
    // return pose.transformBy(new Transform2d(0, offsetMeters, Rotation2d.ZERO));

  }

  public static Pose2d getPerpendicularOffsetPose(Pose2d pose, double perpendicularOffsetMeters) {
    Translation2d offsetTranslation = pose.getTranslation()
        .plus(
            new Translation2d(
                perpendicularOffsetMeters * pose.getRotation().getCos(),
                perpendicularOffsetMeters * pose.getRotation().getSin()));

    return new Pose2d(offsetTranslation, pose.getRotation());

    // But this way simpler to reason about & understand
    // return pose.transformBy(new Transform2d(perpendicularOffsetMeters, 0, Rotation2d.ZERO));

  }

  public static Pose2d getOffsetPose(
      Pose2d pose, double parellelOffsetMeters, double perpendicularOffsetMeters) {
    return getPerpendicularOffsetPose(
        getParallelOffsetPose(pose, parellelOffsetMeters), perpendicularOffsetMeters);
  }

  /**
   * @see https://en.wikipedia.org/wiki/Vector_projection#Scalar_projection
   */
  public static double getParallelError(Pose2d origin, Pose2d target) {
    Translation2d originToTarget = origin.minus(target).getTranslation();
    Rotation2d angleBetween = originToTarget.getAngle().orElse(Rotation2d.ZERO);
    double parallelError = originToTarget.getNorm() * angleBetween.getSin();

    return parallelError;

    // return -origin.minus(target).getY();
  }

  /**
   * @see https://en.wikipedia.org/wiki/Vector_projection#Scalar_projection
   */
  public static double getPerpendicularError(Pose2d origin, Pose2d target) {
    Translation2d originToTarget = origin.minus(target).getTranslation();
    Rotation2d angleBetween = originToTarget.getAngle().orElse(Rotation2d.ZERO);
    double perpendicularError = originToTarget.getNorm() * angleBetween.getCos();

    return perpendicularError;

    // return -origin.minus(target).getX();
  }
}
