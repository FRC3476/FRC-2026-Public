package frc.robot.subsystems.vision;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.lib.time.RobotTime;
import frc.lib.util.LoopTimingLogger;
import frc.robot.RobotState;
import frc.robot.game_util.FieldConstants;
import java.util.ArrayList;
import java.util.List;
import java.util.ListIterator;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class FuelTracker {

    private record TrackedObject(Pose3d pose, double timestampSeconds, double tx) {}

    private final Supplier<List<Pose3d>> fuelListSupplier;
    private final Supplier<List<Double>> txListSupplier;
    private List<TrackedObject> trackedObjectList = new ArrayList<>();
    private final List<TrackedObject> newObjects = new ArrayList<>();
    private int maxDensityX = 0;
    private int maxDensityY = 0;
    private double maxDensity = 0;
    private double minBoundX = VisionConstants.densityAreaMinX;
    private double maxBoundX = VisionConstants.densityAreaMaxX;

    public FuelTracker(Supplier<List<Pose3d>> fuelListSupplier, Supplier<List<Double>> txListSupplier) {
        this.fuelListSupplier = fuelListSupplier;
        this.txListSupplier = txListSupplier;
    }

    public void update() {
        List<Pose3d> fuelList = fuelListSupplier.get();
        List<Double> txList = txListSupplier.get();
        double timestampSeconds = RobotTime.getTimestampSeconds();

        ListIterator<TrackedObject> objectIterator = trackedObjectList.listIterator();
        double objTx = 0;
        Translation2d robotTranslation = RobotState.getGlobalPose().getTranslation();
        Translation2d objectTranslation;
        LoopTimingLogger.startTiming("FuelTrackerUpdate1");
        while (objectIterator.hasNext()) {
            TrackedObject object = objectIterator.next();
            // objTx = Units.radiansToDegrees(MathHelpers.angleBetween(
            //         object.pose.toPose2d().getTranslation(),
            //         RobotState.getGlobalPose().getTranslation()));
            objectTranslation = object.pose.toPose2d().getTranslation();
            objTx = RobotState.getGlobalPose()
                    .getRotation()
                    .minus(new Rotation2d(Math.atan2(
                            objectTranslation.getY() - robotTranslation.getY(),
                            objectTranslation.getX() - robotTranslation.getX())))
                    .getDegrees(); // wrong - should be calculated with front camera pose
            // .minus(RobotState.getGlobalPose().getRotation())
            // .getDegrees();
            // Logger.recordOutput("Vision/lastTX", objTx);
            if (timestampSeconds - object.timestampSeconds > VisionConstants.fuelTrackingMemorySeconds
                    || (Math.abs(objTx) < VisionConstants.fuelMaxTxDegrees
                            && robotTranslation.getDistance(objectTranslation)
                                    < VisionConstants.fuelSightRangeMeters)) {
                objectIterator.remove();
            }
        }
        LoopTimingLogger.endTiming("FuelTrackerUpdate1");
        LoopTimingLogger.startTiming("FuelTrackerUpdate2");

        // double fuelTx = 0;
        // double objTx = 0;
        int i = 0;
        for (Pose3d fuelPose : fuelList) {
            // ListIterator<TrackedObject> objectIterator = trackedObjectList.listIterator();
            // fuelTx = Units.radiansToDegrees(MathHelpers.angleBetween(
            //         fuelPose.toPose2d().getTranslation(),
            //         RobotState.getGlobalPose().getTranslation()));
            // Logger.recordOutput("Vision/lastTX", fuelTx);

            // while (objectIterator.hasNext()) {
            //     TrackedObject object = objectIterator.next();
            //     objTx = Units.radiansToDegrees(MathHelpers.angleBetween(
            //             object.pose.toPose2d().getTranslation(),
            //             RobotState.getGlobalPose().getTranslation()));
            //     if (object.pose().minus(fuelPose).getTranslation().getNorm()
            //                     < VisionConstants.fuelTrackingLeniencyMeters
            //             && Math.abs(objTx) < VisionConstants.objDetectionCameraFOV / 2) {
            //         objectIterator.remove();
            //     }
            // }
            objectTranslation = fuelPose.toPose2d().getTranslation();
            objTx = RobotState.getGlobalPose()
                    .getRotation()
                    .minus(new Rotation2d(Math.atan2(
                            objectTranslation.getY() - robotTranslation.getY(),
                            objectTranslation.getX() - robotTranslation.getX())))
                    .getDegrees();
            if (Math.abs(objTx) < VisionConstants.fuelMaxTxDegrees
                    && robotTranslation.getDistance(objectTranslation) < VisionConstants.fuelSightRangeMeters) {
                newObjects.add(new TrackedObject(fuelPose, timestampSeconds, txList.get(i)));
            }
            i++;
        }
        trackedObjectList.addAll(newObjects);
        newObjects.clear();
        LoopTimingLogger.endTiming("FuelTrackerUpdate2");
    }

    public Pose3d[] getObjectPoses() {
        return trackedObjectList.stream().map(TrackedObject::pose).toArray(Pose3d[]::new);
    }

    public List<Pose3d> getObjectPosesArrayList() {
        return trackedObjectList.stream().map(TrackedObject::pose).toList();
    }

    public void updateDensity() {
        double[][] fieldBins = new double[VisionConstants.densityRows][VisionConstants.densityColumns];
        Pose3d[] objectPoses = getObjectPoses();
        int xIndex;
        int yIndex;
        maxDensity = 0;
        double loopnum = 0;
        double objectX;
        Translation2d objectTranslation;
        for (Pose3d objectPose : objectPoses) {
            objectTranslation = objectPose.toPose2d().getTranslation();
            objectX = objectTranslation.getX();
            if (objectX < minBoundX || objectX > maxBoundX) {
                continue;
            }
            objectX -= minBoundX;
            xIndex = (int) MathUtil.clamp(
                    (objectX * VisionConstants.densityColumns) / (maxBoundX - minBoundX),
                    0,
                    VisionConstants.densityColumns - 1);
            yIndex = (int) MathUtil.clamp(
                    (objectTranslation.getY() * VisionConstants.densityRows) / FieldConstants.fieldWidthMeters,
                    0,
                    VisionConstants.densityRows - 1);
            for (int i = -VisionConstants.neighborRadius; i <= VisionConstants.neighborRadius; i++) {
                if (yIndex + i >= VisionConstants.densityRows || yIndex + i < 0) {
                    continue;
                }
                for (int j = -VisionConstants.neighborRadius; j <= VisionConstants.neighborRadius; j++) {
                    loopnum++;
                    if (xIndex + j >= VisionConstants.densityColumns || xIndex + j < 0) {
                        continue;
                    }
                    fieldBins[yIndex + i][xIndex + j] += 1 / (1 + Math.abs(i) + Math.abs(j));
                    if (fieldBins[yIndex + i][xIndex + j] > maxDensity) {
                        maxDensity = fieldBins[yIndex + i][xIndex + j];
                        maxDensityX = xIndex + j;
                        maxDensityY = yIndex + i;
                    }
                }
            }
        }
        if (VisionConstants.densityVisualizationEnabled) {
            List<Pose3d> densityVisualization = new ArrayList<>();
            double y = 0;
            double x = 0;
            for (double[] row : fieldBins) {
                y++;
                x = 0;
                for (double bin : row) {
                    x++;
                    densityVisualization.add(new Pose3d(x * 0.1, y * 0.1, bin, Rotation3d.kZero));
                }
            }
            Logger.recordOutput("Vision/densityVisualization", densityVisualization.toArray(new Pose3d[0]));
        }
        Logger.recordOutput("Vision/densityLoops", loopnum);
    }

    public Optional<Translation2d> getHighestDensityTranslation() {
        if (maxDensity == 0) {
            // either we see zero fuel or we have no density value
            return Optional.empty();
        }
        // adding 0.5 to the indexes so the pose is in the center of the bin
        return Optional.of(new Translation2d(
                (maxDensityX + 0.5) * ((maxBoundX - minBoundX) / VisionConstants.densityColumns) + minBoundX,
                (maxDensityY + 0.5) * (FieldConstants.fieldWidthMeters / VisionConstants.densityRows)));
    }

    public void setDensityBounds(double minX, double maxX) {
        minBoundX = minX;
        maxBoundX = maxX;
    }
}
