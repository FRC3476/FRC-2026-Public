package first.lib.physics.joints;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

import first.lib.physics.PhysUtil;
import first.lib.physics.RigidBody;
import first.lib.physics.RigidBodyState;

/**
 * A pin joint (e.g. an arm pivot): the child rotates about the joint frame's +z axis by q radians (right-hand rule).
 */
public class RevoluteJoint extends SingleAxisJoint {
  /** Continuous (no limits). See {@link SingleAxisJoint} for the mount frames. */
  public RevoluteJoint(Transform3d parentMount, Transform3d childMount, RigidBody child) {
    super(parentMount, childMount, child,
        Double.NEGATIVE_INFINITY, Double.POSITIVE_INFINITY);
  }

  /** Rotation limited to [qMin, qMax] radians. See {@link SingleAxisJoint} for the mount frames. */
  public RevoluteJoint(Transform3d parentMount, Transform3d childMount, RigidBody child,
      double qMin, double qMax) {
    super(parentMount, childMount, child, qMin, qMax);
  }

  /**
   * Get the state for the Joint's child. For a revolute joint (e.g., an arm), q is the child's rotation in radians from
   * the joint's zero position about its z-axis. qd and qdd are its velocity (rad/s) and acceleration (rad/s/s) in the
   * same coordinates.
   */
  @Override
  public RigidBodyState childState(RigidBodyState parent, JointState js) {
    double q = js.q(), qd = js.qd(), qdd = js.qdd();
    checkLimits(q);
    Pose3d jw = jointWorld(parent); // pose of parent's mount in world coordinates
    Translation3d pJ = jw.getTranslation(); // position of parent's mount in world coordinates
    // joint z-axis (rotation axis) in world coordinates
    Translation3d u = PhysUtil.rotatedZAxis(jw.getRotation());

    // child joint frame in world coordinates (parent frame rotated by q)
    Pose3d jc = jw.transformBy(new Transform3d(Translation3d.ZERO, new Rotation3d(0, 0, q)));

    // child state is parent + child + terms like gyroscopic
    Translation3d omega = parent.omega.plus(u.times(qd)); // parent velocity + child velocity
    Translation3d alpha = parent.alpha // parent acceleration
        .plus(u.times(qdd)) // acceleration about the axis
        .plus(PhysUtil.cross(parent.omega, u.times(qd))); // gyroscopic term

    // No relative translation for revolute joint: position is the joint origin's
    return RigidBodyState.atPoint(child, childPose(jc), pJ,
        parent.velocityAt(pJ), parent.accelerationAt(pJ), omega, alpha);
  }
}
