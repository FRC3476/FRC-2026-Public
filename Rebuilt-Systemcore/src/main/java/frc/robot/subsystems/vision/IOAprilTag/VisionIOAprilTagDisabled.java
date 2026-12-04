package frc.robot.subsystems.vision.IOAprilTag;

import frc.robot.subsystems.vision.VisionIOAprilTag;
import org.wpilib.math.geometry.Transform3d;

public class VisionIOAprilTagDisabled implements VisionIOAprilTag {
  @Override
  public String getName() {
    return "";
  }

  @Override
  public Transform3d getRobotToCamera() {
    return Transform3d.ZERO;
  }

  @Override
  public void updateInputs(VisionIOAprilTagInputs inputs) {
    // NO OP
  }
}
