package first.lib.physics.joints;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

import first.lib.physics.RigidBody;
import first.lib.physics.RigidBodyState;

/**
 * A rigid attachment: the child moves exactly with its parent. It needs no {@link JointState}. If nothing needs the
 * child's state separately, {@link #merge} folds it into the parent body instead.
 */
public class FixedJoint implements Joint {
  /** Pose of the mount frame in the parent body frame. */
  public final Transform3d parentMount;
  /** Pose of the same mount frame in the child body frame. */
  public final Transform3d childMount;
  private final RigidBody child;

  /**
   * @param parentMount pose of the mount frame in the parent body frame
   * @param childMount pose of the same mount frame in the child body frame
   * @param child the attached body, in its own body frame
   */
  public FixedJoint(Transform3d parentMount, Transform3d childMount, RigidBody child) {
    this.parentMount = parentMount;
    this.childMount = childMount;
    this.child = child;
  }

  @Override
  public RigidBody childBody() {
    return child;
  }

  /** For fixed joints, use {@link #childState(RigidBodyState)}. js is ignored. */
  @Override
  public RigidBodyState childState(RigidBodyState parent, JointState js) {
    Pose3d jw = parent.worldPose.transformBy(parentMount); // pose of parent's mount in world coordinates
    Translation3d p = jw.getTranslation(); // position of parent's mount in world coordinates
    // fixed joint: moves with the parent
    return RigidBodyState.atPoint(child, jw.transformBy(childMount.inverse()), p,
        parent.velocityAt(p), parent.accelerationAt(p), parent.omega, parent.alpha);
  }

  /**
   * Get the state for the Joint's child for a fixed joint (e.g., a part mounted to another part).
   */
  public RigidBodyState childState(RigidBodyState parent) {
    return childState(parent, JointState.ZERO);
  }

  /** Collapse the child into the parent's frame as a single rigid body: {@code parentBody} plus the child. */
  public RigidBody merge(RigidBody parentBody) {
    Transform3d childInParent = parentMount.plus(childMount.inverse());
    return parentBody.combineWith(child.transformedBy(childInParent));
  }
}
