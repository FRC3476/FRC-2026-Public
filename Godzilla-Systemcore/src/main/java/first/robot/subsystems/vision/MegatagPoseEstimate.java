package first.robot.subsystems.vision;

import java.nio.ByteBuffer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.util.struct.Struct;
import org.wpilib.util.struct.StructSerializable;

public record MegatagPoseEstimate(
    Pose2d fieldToRobot,
    double timestampSeconds,
    double latency,
    double avgTagArea,
    double quality,
    int[] fiducialIds)
    implements
      StructSerializable {

  public MegatagPoseEstimate {
    if (fieldToRobot == null) {
      fieldToRobot = Pose2d.ZERO;
    }
    if (fiducialIds == null) {
      fiducialIds = new int[0];
    }
  }

  /** Converts a Limelight pose estimate to a MegatagPoseEstimate. */
  public static MegatagPoseEstimate fromLimelight(LimelightHelpers.PoseEstimate poseEstimate) {
    Pose2d fieldToRobot = poseEstimate.pose;
    if (fieldToRobot == null) {
      fieldToRobot = Pose2d.ZERO;
    }
    int[] fiducialIds = new int[poseEstimate.rawFiducials.length];
    for (int i = 0; i < poseEstimate.rawFiducials.length; i++) {
      if (poseEstimate.rawFiducials[i] != null) {
        fiducialIds[i] = poseEstimate.rawFiducials[i].id;
      }
    }
    return new MegatagPoseEstimate(
        fieldToRobot,
        poseEstimate.timestampSeconds,
        poseEstimate.latency,
        poseEstimate.avgTagArea,
        fiducialIds.length > 1 ? 1.0 : 1.0 - poseEstimate.rawFiducials[0].ambiguity,
        fiducialIds);
  }

  public static final MegatagPoseEstimateStruct struct = new MegatagPoseEstimateStruct();

  public static class MegatagPoseEstimateStruct implements Struct<MegatagPoseEstimate> {

    @Override
    public Class<MegatagPoseEstimate> getTypeClass() {
      return MegatagPoseEstimate.class;
    }

    @Override
    public String getTypeString() {
      return "record:MegatagPoseEstimate";
    }

    @Override
    public int getSize() {
      return Pose2d.struct.getSize() + 3 * Double.BYTES;
    }

    @Override
    public String getSchema() {
      return "Pose2d fieldToRobot; double timestampSeconds; double latency; double avgTagArea";
    }

    @Override
    public Struct<?>[] getNested() {
      return new Struct<?>[] {Pose2d.struct};
    }

    @Override
    public MegatagPoseEstimate unpack(ByteBuffer bb) {
      Pose2d fieldToRobot = Pose2d.struct.unpack(bb);
      double timestampSeconds = bb.getDouble();
      double latency = bb.getDouble();
      double avgTagArea = bb.getDouble();
      double quality = bb.getDouble();
      int[] fiducialIds = new int[0];
      return new MegatagPoseEstimate(
          fieldToRobot, timestampSeconds, latency, avgTagArea, quality, fiducialIds);
    }

    @Override
    public void pack(ByteBuffer bb, MegatagPoseEstimate value) {
      Pose2d.struct.pack(bb, value.fieldToRobot());
      bb.putDouble(value.timestampSeconds());
      bb.putDouble(value.latency());
      bb.putDouble(value.avgTagArea());
      bb.putDouble(value.quality());
    }

    @Override
    public String getTypeName() {
      return "MegatagPoseEstimate";
    }
  }
}
