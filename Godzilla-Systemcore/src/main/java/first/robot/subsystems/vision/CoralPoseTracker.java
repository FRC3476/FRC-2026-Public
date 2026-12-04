package first.robot.subsystems.vision;

import first.robot.field.FieldUtils;
import first.robot.RobotState;
import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;
import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.Timer;
import org.wpilib.util.struct.Struct;

public class CoralPoseTracker {
  private List<CoralPoseObservation> observations = new ArrayList<>();

  public class CoralPoseObservation implements Struct<CoralPoseObservation> {
    Translation2d pose;
    double lastObservation;
    int numObservations;

    CoralPoseObservation(Pose2d pose) {
      this.pose = pose.getTranslation();
      this.lastObservation = Timer.getMonotonicTimestamp();
      this.numObservations = 1;
    }

    CoralPoseObservation(double posex, double posey, double lastObservation, int numObservations) {
      this.pose = new Translation2d(posex, posey);
      this.lastObservation = lastObservation;
      this.numObservations = numObservations;
    }

    CoralPoseObservation() {
      this.pose = Translation2d.ZERO;
      this.lastObservation = 0;
      this.numObservations = 0;
    }

    @Override
    public Class<CoralPoseObservation> getTypeClass() {
      return CoralPoseObservation.class;
    }

    @Override
    public String getTypeName() {
      return "CoralPoseObservation";
    }

    @Override
    public int getSize() {
      return 16 + 8 + 4; // translation2d 16 bytes, double 8 bytes, int 4 bytes
    }

    @Override
    public String getSchema() {
      return "Translation2d pose; double lastObservation; int numObservations";
    }

    @Override
    public void pack(ByteBuffer bb, CoralPoseObservation data) {
      bb.putDouble(data.pose.getX());
      bb.putDouble(data.pose.getY());
      bb.putDouble(data.lastObservation);
      bb.putInt(data.numObservations);
    }

    @Override
    public CoralPoseObservation unpack(ByteBuffer bb) {
      double posex = bb.getDouble();
      double posey = bb.getDouble();
      double lastObservation = bb.getDouble();
      int numObservations = bb.getInt();
      return new CoralPoseObservation(posex, posey, lastObservation, numObservations);
    }

    boolean isClose(Pose2d other) {
      return other.getTranslation().minus(pose).getNorm() < VisionConstants.coralObservationDistanceThreshold;
    }

    void update(Pose2d newPose) {
      pose = newPose.getTranslation();
      lastObservation = Timer.getMonotonicTimestamp();
      numObservations++;
    }

    double distanceToRobot() {
      return RobotState.getGlobalPose().getTranslation().minus(pose).getNorm();
    }
  }

  public CoralPoseTracker() {
    this.observations = new ArrayList<>();
  }

  public CoralPoseObservation[] getObservations() {
    return observations.toArray(new CoralPoseObservation[0]);
  }

  public void addObservations(ArrayList<Pose2d> coralPoses) {
    for (Pose2d coralPose : coralPoses) {
      boolean newObservation = true;
      if (!FieldUtils.isInsideField(coralPose, -0.05)) {
        continue;
      }
      for (CoralPoseObservation observation : observations) {
        if (observation.isClose(coralPose)) {
          observation.update(coralPose);
          newObservation = false;
          break;
        }
      }
      if (newObservation) {
        observations.add(new CoralPoseObservation(coralPose));
      }
    }
    Iterator<CoralPoseObservation> iterator = observations.iterator();
    while (iterator.hasNext()) {
      CoralPoseObservation observation = iterator.next();
      if (Timer.getMonotonicTimestamp() - observation.lastObservation > VisionConstants.coralObservationTimeThreshold) {
        iterator.remove();
      }
    }
  }

  public Optional<Pose2d> getCoralPose() {
    if (observations.isEmpty()) {
      return Optional.empty();
    }
    CoralPoseObservation bestObservation = new CoralPoseObservation();
    for (CoralPoseObservation observation : observations) {
      if (observation.distanceToRobot() < bestObservation.distanceToRobot()
          || bestObservation.numObservations < VisionConstants.coralObservationMinObservations
              && observation.numObservations >= VisionConstants.coralObservationMinObservations) {
        bestObservation = observation;
      }
    }
    if (bestObservation.numObservations < VisionConstants.coralObservationMinObservations) {
      return Optional.empty();
    }
    return Optional.of(new Pose2d(bestObservation.pose, RobotState.getGlobalPose().getRotation()));
  }
}
