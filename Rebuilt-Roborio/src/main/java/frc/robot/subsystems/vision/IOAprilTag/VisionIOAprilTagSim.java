package frc.robot.subsystems.vision.IOAprilTag;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.FieldObject2d;
import frc.lib.util.Util.RobotRelativeTransform;
import frc.robot.subsystems.vision.VisionConstants;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;

public class VisionIOAprilTagSim extends VisionIOAprilTagHardware {
    private final PhotonCameraSim cameraSim;

    public VisionIOAprilTagSim(String cameraName, RobotRelativeTransform robotToCamera) {
        super(cameraName, robotToCamera);

        SimCameraProperties cameraProp = new SimCameraProperties();

        // Thrifty 92 degree FOV camera at 1600x1300 (matches Sandspit USBC/USB3 hardware)
        cameraProp.setCalibration(1600, 1300, Rotation2d.fromDegrees(95));
        // Approximate detection noise with average and standard deviation error in pixels.
        cameraProp.setCalibError(0.25, 0.08);
        // Set the camera image capture framerate (Note: this is limited by robot loop rate).
        cameraProp.setFPS(20);
        // The average and standard deviation in milliseconds of image data latency.
        cameraProp.setAvgLatencyMs(35);
        cameraProp.setLatencyStdDevMs(5);

        cameraSim = new PhotonCameraSim(camera, cameraProp);

        cameraSim.enableDrawWireframe(true);
        cameraSim.setWireframeResolution(1);
        cameraSim.setMaxSightRange(10);
        cameraSim.enableRawStream(true);
        cameraSim.enableProcessedStream(true);

        VisionConstants.aprilTagSim.ifPresent(
                visionSim -> visionSim.addCamera(cameraSim, robotToCamera.getTransform()));
    }

    @Override
    public void updateInputs(VisionIOAprilTagInputs inputs) {

        VisionConstants.aprilTagSim.ifPresent(visionSim -> {
            FieldObject2d visionEstimation = visionSim.getDebugField().getObject("VisionEstimation");

            if (inputs.poseObservations.length != 0) {
                visionEstimation.setPoses(inputs.poseObservations[0].robotPose().toPose2d());
            } else {
                visionEstimation.setPoses();
            }
        });
        super.updateInputs(inputs);
    }
}
