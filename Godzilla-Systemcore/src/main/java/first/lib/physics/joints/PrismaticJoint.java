package first.lib.physics.joints;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

import first.lib.physics.PhysUtil;
import first.lib.physics.RigidBody;
import first.lib.physics.RigidBodyState;

/** A sliding joint (e.g. an elevator stage): the child translates along the joint frame's +z axis by q meters. */
public class PrismaticJoint extends SingleAxisJoint {
  /** Unlimited travel. See {@link SingleAxisJoint} for the mount frames. */
  public PrismaticJoint(Transform3d parentMount, Transform3d childMount, RigidBody child) {
    super(parentMount, childMount, child,
        Double.NEGATIVE_INFINITY, Double.POSITIVE_INFINITY);
  }

  /** Travel limited to [qMin, qMax] meters. See {@link SingleAxisJoint} for the mount frames. */
  public PrismaticJoint(Transform3d parentMount, Transform3d childMount, RigidBody child,
      double qMin, double qMax) {
    super(parentMount, childMount, child, qMin, qMax);
  }

  /**
   * Get the state for the Joint's child. For a prismatic joint (e.g., an elevator), q is the child's position in meters
   * from the joint's zero position along its z-axis. qd and qdd are its velocity (m/s) and acceleration (m/s/s) in the
   * same coordinates.
   */
  @Override
  public RigidBodyState childState(RigidBodyState parent, JointState js) {
    double q = js.q(), qd = js.qd(), qdd = js.qdd();
    checkLimits(q);
    Pose3d jw = jointWorld(parent); // pose of parent's mount in world coordinates
    Translation3d u = PhysUtil.rotatedZAxis(jw.getRotation()); // joint z-axis (sliding axis) in world coordinates

    // child joint frame in world coordinates (parent frame translated by q)
    Pose3d jc = jw.transformBy(new Transform3d(0, 0, q, Rotation3d.ZERO));
    Translation3d pC = jc.getTranslation(); // child joint origin in world coordinates

    // child state is parent + child + terms like Coriolis
    Translation3d v = parent.velocityAt(pC).plus(u.times(qd)); // parent velocity + child velocity
    Translation3d a = parent.accelerationAt(pC) // Parent acceleration
        .plus(u.times(qdd)) // sliding acceleration along the axis
        .plus(PhysUtil.cross(parent.omega, u).times(2 * qd)); // Coriolis (parent is spinning)

    // No relative rotation for prismatic joint: omega and alpha are the parent's.
    return RigidBodyState.atPoint(child, childPose(jc), pC, v, a, parent.omega, parent.alpha);
  }
}
