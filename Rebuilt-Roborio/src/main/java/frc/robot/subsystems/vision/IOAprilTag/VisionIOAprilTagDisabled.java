package frc.robot.subsystems.vision.IOAprilTag;

import edu.wpi.first.math.geometry.Transform3d;
import frc.robot.subsystems.vision.VisionIOAprilTag;

public class VisionIOAprilTagDisabled implements VisionIOAprilTag {
    @Override
    public String getName() {
        return "";
    }

    @Override
    public Transform3d getRobotToCamera() {
        return Transform3d.kZero;
    }

    @Override
    public void updateInputs(VisionIOAprilTagInputs inputs) {
        // NO OP
    }
}
