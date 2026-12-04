package first.robot.subsystems.vision.IOObjDetection;

import org.wpilib.math.geometry.Transform3d;

import first.robot.subsystems.vision.VisionIOObjDetection;

public class VisionIOObjDetectionDisabled implements VisionIOObjDetection {
  @Override
  public String getName() {
    return "";
  }

  @Override
  public Transform3d getRobotToCamera() {
    return Transform3d.ZERO;
  }

  @Override
  public void updateInputs(VisionIOObjDetectionInputs inputs) {
    // NO OP
  }
}
