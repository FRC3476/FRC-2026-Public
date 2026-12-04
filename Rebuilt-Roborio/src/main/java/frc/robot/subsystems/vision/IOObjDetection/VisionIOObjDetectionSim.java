package frc.robot.subsystems.vision.IOObjDetection;

import edu.wpi.first.math.geometry.Rotation2d;
import frc.lib.util.Util.RobotRelativeTransform;
import frc.robot.RobotState;
import frc.robot.subsystems.vision.VisionConstants;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;

public class VisionIOObjDetectionSim extends VisionIOObjDetectionHardware {
    private final PhotonCameraSim cameraSim;

    public VisionIOObjDetectionSim(
            String cameraName, RobotRelativeTransform robotToCamera, RobotState robotState, boolean calculatePoses) {
        super(cameraName, robotToCamera, robotState, calculatePoses);

        SimCameraProperties cameraProp = new SimCameraProperties();

        // A 640 x 480 camera with a 100 degree diagonal FOV.
        cameraProp.setCalibration(640, 480, Rotation2d.fromDegrees(92));
        // Approximate detection noise with average and standard deviation error in pixels.
        cameraProp.setCalibError(0.25, 0.08);
        // Set the camera image capture framerate (Note: this is limited by robot loop rate).
        cameraProp.setFPS(100);
        // The average and standard deviation in milliseconds of image data latency.
        cameraProp.setAvgLatencyMs(35);
        cameraProp.setLatencyStdDevMs(5);

        cameraSim = new PhotonCameraSim(camera, cameraProp);

        cameraSim.enableDrawWireframe(true);
        cameraSim.setWireframeResolution(1);
        cameraSim.setMaxSightRange(15);
        cameraSim.setMinTargetAreaPercent(0);
        cameraSim.enableRawStream(true);
        cameraSim.enableProcessedStream(true);

        VisionConstants.objDetectionSim.ifPresent(
                visionSim -> visionSim.addCamera(cameraSim, robotToCamera.getTransform()));
    }
}
