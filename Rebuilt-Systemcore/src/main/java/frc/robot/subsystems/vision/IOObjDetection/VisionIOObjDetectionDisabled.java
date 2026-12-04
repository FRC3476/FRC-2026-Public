package frc.robot.subsystems.vision.IOObjDetection;

import frc.robot.subsystems.vision.VisionIOObjDetection;
import org.wpilib.math.geometry.Transform3d;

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
