package first.robot.subsystems.vision.IOAprilTag;

import org.wpilib.math.geometry.Transform3d;

import first.robot.subsystems.vision.VisionIOAprilTag;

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
