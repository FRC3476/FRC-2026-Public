package first.robot.subsystems.vision;

import java.util.ArrayList;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicReference;
import org.littletonrobotics.junction.AutoLogOutput;
import org.wpilib.util.Pair;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;

/** Hardware implementation of VisionIO using Limelight cameras. */
public class VisionIOHardwareLimelight implements VisionIO {
  NetworkTable tableA = NetworkTableInstance.getDefault().getTable(VisionConstants.kLimelightATableName);
  NetworkTable tableB = NetworkTableInstance.getDefault().getTable(VisionConstants.kLimelightBTableName);
  AtomicReference<VisionIOInputs> latestInputs = new AtomicReference<>(new VisionIOInputs());
  int imuMode = 1;

  double coral_tx = 0.0;
  double coral_ty = 0.0;
  double coral_txnc = 0.0;
  double coral_tync = 0.0;
  Optional<ArrayList<Pair<Double, Double>>> lastCoralTNCs = Optional.empty();

  private static final double[] DEFAULT_STDDEVS = new double[VisionConstants.kExpectedStdDevArrayLength];

  /** Creates a new Limelight vision IO instance. */
  public VisionIOHardwareLimelight() {
    setLLSettings();
  }

  /** Configures Limelight camera poses in robot coordinate system. */
  private void setLLSettings() {
    double[] cameraAPose = {
        VisionConstants.kRobotToCameraAForward,
        VisionConstants.kRobotToCameraASide,
        VisionConstants.kCameraAHeightOffGroundMeters,
        VisionConstants.kCameraARollDegrees,
        VisionConstants.kCameraAPitchDegrees,
        VisionConstants.kCameraAYawOffset.getDegrees()
    };

    // tableA.getEntry("camerapose_robotspace_set").setDoubleArray(cameraAPose);

    double[] cameraBPose = {
        VisionConstants.kRobotToCameraBForward,
        VisionConstants.kRobotToCameraBSide,
        VisionConstants.kCameraBHeightOffGroundMeters,
        VisionConstants.kCameraBRollDegrees,
        VisionConstants.kCameraBPitchDegrees,
        VisionConstants.kCameraBYawOffset.getDegrees()
    };

    // tableB.getEntry("camerapose_robotspace_set").setDoubleArray(cameraBPose);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    readCameraData(tableA, inputs.cameraA, VisionConstants.kLimelightATableName);
    readCameraData(tableB, inputs.cameraB, VisionConstants.kLimelightBTableName);
    latestInputs.set(inputs);
  }

  /** Reads data from a single Limelight camera. */
  private void readCameraData(
      NetworkTable table, VisionIOInputs.CameraInputs camera, String limelightName) {
    camera.seesTarget = table.getEntry("tv").getDouble(0) == 1.0;
    if (camera.seesTarget) {
      try {
        var megatag = LimelightHelpers.getBotPoseEstimate_wpiBlue(limelightName);
        var robotPose3d = LimelightHelpers.toPose3D(LimelightHelpers.getBotPose_wpiBlue(limelightName));

        if (megatag != null) {
          camera.megatagPoseEstimate = MegatagPoseEstimate.fromLimelight(megatag);
          camera.megatagCount = megatag.tagCount;
          camera.fiducialObservations = FiducialObservation.fromLimelight(megatag.rawFiducials);
          camera.megatagDistance = megatag.avgTagDist; // have no clue if this value is accurate
        }

        // Read MegaTag2 data (only when single tag is in view)
        var megatag2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(limelightName);
        if (megatag2 != null && megatag2.tagCount == 1) {
          camera.megatag2PoseEstimate = MegatagPoseEstimate.fromLimelight(megatag2);
          camera.megatag2Count = megatag2.tagCount;
          camera.megatag2Distance = megatag2.avgTagDist;
        }

        if (robotPose3d != null) {
          camera.pose3d = robotPose3d;
        }

        camera.standardDeviations = table.getEntry("stddevs").getDoubleArray(DEFAULT_STDDEVS);
      } catch (ArrayIndexOutOfBoundsException e) {
        System.err.println("Limelight ArrayIndex error (don't print this): " + e.getMessage());
      } catch (Exception e) {
        System.err.println("Error processing Limelight data: " + e.getMessage());
      }
    }
  }

  // our code c:
  // object detection methods

  @Override
  @AutoLogOutput(key = "Vision/Coral Detected?")
  public boolean isCoralDetected() {
    return LimelightHelpers.getDetectorClass(VisionConstants.DETECTION_LIMELIGHT).equals("CORAL");
  }

  @Override
  public double getCoralTx() {
    coral_tx = isCoralDetected() ? LimelightHelpers.getTX(VisionConstants.DETECTION_LIMELIGHT) : coral_tx;
    return coral_tx;
  }

  @Override
  public double getCoralTy() {
    coral_ty = isCoralDetected() ? LimelightHelpers.getTY(VisionConstants.DETECTION_LIMELIGHT) : coral_ty;
    return coral_ty;
  }

  @Override
  public double getCoralTxNc() {
    coral_txnc = isCoralDetected()
        ? LimelightHelpers.getTXNC(VisionConstants.DETECTION_LIMELIGHT)
        : coral_txnc;
    return coral_txnc;
  }

  @Override
  public double getCoralTyNc() {
    coral_tync = isCoralDetected()
        ? LimelightHelpers.getTYNC(VisionConstants.DETECTION_LIMELIGHT)
        : coral_tync;
    return coral_tync;
  }

  @Override
  public Optional<ArrayList<Pair<Double, Double>>> getAllCoralTNCs() {
    if (!isCoralDetected()) {
      return Optional.empty();
    }
    LimelightHelpers.RawDetection[] detections = LimelightHelpers.getRawDetections(VisionConstants.DETECTION_LIMELIGHT);
    ArrayList<Pair<Double, Double>> tncs = new ArrayList<Pair<Double, Double>>(detections.length);
    for (int i = 0; i < detections.length; i++) {
      tncs.add(
          new Pair<Double, Double>(
              detections[i].txnc, detections[i].tync)); // Assuming 'name' is the member variable
    }
    if (lastCoralTNCs.isPresent()) {
      if (lastCoralTNCs.get().equals(tncs)) {
        // no update from limelight yet
        return Optional.empty();
      }
    }
    return Optional.of(tncs);
  }
}
