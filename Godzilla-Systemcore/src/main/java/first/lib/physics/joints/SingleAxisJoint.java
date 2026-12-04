package first.lib.physics.joints;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;

import first.lib.physics.RigidBody;
import first.lib.physics.RigidBodyState;

/**
 * A joint with one degree of freedom along or about the joint frame's +z axis. The parent-side and child-side joint
 * frames coincide at q = 0.
 */
public abstract class SingleAxisJoint implements Joint {
  /** Pose of the joint frame in the parent body frame; its +z is the joint axis. */
  public final Transform3d parentMount;
  /** Pose of the joint frame in the child body frame (the same frame as {@link #parentMount} at q = 0). */
  public final Transform3d childMount;
  /** Joint coordinate limits (m or rad), inclusive; infinite for unlimited travel. */
  public final double qMin, qMax;
  /** The body this joint moves. */
  protected final RigidBody child;

  /**
   * @param parentMount pose of the joint frame in the parent body frame (+z = axis)
   * @param childMount pose of the joint frame in the child body frame
   * @param child the moving body, in its own body frame
   * @param qMin lower joint limit, inclusive
   * @param qMax upper joint limit, inclusive
   * @throws IllegalArgumentException if {@code qMin > qMax}
   */
  protected SingleAxisJoint(Transform3d parentMount, Transform3d childMount, RigidBody child,
      double qMin, double qMax) {
    if (qMin > qMax)
      throw new IllegalArgumentException("qMin > qMax");
    this.parentMount = parentMount;
    this.childMount = childMount;
    this.child = child;
    this.qMin = qMin;
    this.qMax = qMax;
  }

  @Override
  public RigidBody childBody() {
    return child;
  }

  /** True if q is within [qMin, qMax]. */
  public boolean inLimits(double q) {
    return q >= qMin && q <= qMax;
  }

  /** Throws IllegalArgumentException if q is outside [qMin, qMax]. */
  protected void checkLimits(double q) {
    if (!inLimits(q)) {
      throw new IllegalArgumentException("q=" + q + " outside [" + qMin + ", " + qMax + "]");
    }
  }

  /** Joint frame (parent side) in world. */
  protected Pose3d jointWorld(RigidBodyState parent) {
    return parent.worldPose.transformBy(parentMount);
  }

  /** Child body pose from the child-side joint frame in world. */
  protected Pose3d childPose(Pose3d childJointWorld) {
    return childJointWorld.transformBy(childMount.inverse());
  }
}
