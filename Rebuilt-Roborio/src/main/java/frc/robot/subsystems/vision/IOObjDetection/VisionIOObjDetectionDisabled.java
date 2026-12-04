package frc.robot.subsystems.vision.IOObjDetection;

import edu.wpi.first.math.geometry.Transform3d;
import frc.robot.subsystems.vision.VisionIOObjDetection;

public class VisionIOObjDetectionDisabled implements VisionIOObjDetection {
    @Override
    public String getName() {
        return "";
    }

    @Override
    public Transform3d getRobotToCamera() {
        return Transform3d.kZero;
    }

    @Override
    public void updateInputs(VisionIOObjDetectionInputs inputs) {
        // NO OP
    }
}
