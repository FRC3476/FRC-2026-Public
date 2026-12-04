package frc.robot.subsystems.vision;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import frc.robot.game_util.FieldUtils;

public class AprilTagAlgorithms {
    /**
     * (Stolen from 4451) The standard deviations of the estimated pose for use with {@link
     * edu.wpi.first.math.estimator.SwerveDrivePoseEstimator SwerveDrivePoseEstimator}. This should
     * only be used when there are targets visible.
     *
     * @param estimatedPose The estimated pose to guess standard deviations for.
     * @param numTags The NUMBER OF targets used in the calc for the pose. Must be a non-zero amount.
     * @param avgDistance The calc'ed average distance used in the calc for the pose.
     * @return The calculated standard deviations. Or INFINITY if not suitable for estimation.
     * @apiNote Calc is short for calculator by the way.
     * @apiNote I'm just using slang guys.
     */
    public static Matrix<N3, N1> getEstimationStdDevs(int numTags, double avgDistance) {
        Matrix<N3, N1> baseStdDevs;
        double distanceExponent;

        if (numTags >= VisionConstants.highConfidenceMinTags) {
            baseStdDevs = VisionConstants.highConfidenceMultiTagStdDevs;
            distanceExponent = VisionConstants.twoTagDistanceExponent;
        } else if (numTags >= 2) {
            baseStdDevs = VisionConstants.twoTagStdDevs;
            distanceExponent = VisionConstants.twoTagDistanceExponent;
        } else {
            baseStdDevs = VisionConstants.singleTagStdDevs;
            distanceExponent = VisionConstants.singleTagDistanceExponent;
        }

        double distanceScale = Math.pow(avgDistance, distanceExponent);
        double tagScale = Math.pow(numTags, VisionConstants.stdDevsNumTagsExponent);

        Matrix<N3, N1> stdDevs = baseStdDevs.times(distanceScale).div(tagScale);

        // Cap XY stdDevs for high-confidence observations
        // if (numTags >= VisionConstants.highConfidenceMinTags) {
        //     double[] data = stdDevs.getData();
        //     double capXY = VisionConstants.maxHighConfidenceXYStdDev;
        //     return VecBuilder.fill(Math.min(data[0], capXY), Math.min(data[1], capXY), data[2]);
        // }

        return stdDevs;
    }

    public static boolean isValidObservation(PoseObservation observation) {
        return FieldUtils.isInsideField(observation.robotPose().toPose2d())
                && observation.ambiguity() < VisionConstants.ambiguityCutoff;
    }
}
