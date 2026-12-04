package first.lib.physics.joints;

import first.lib.physics.RigidBody;
import first.lib.physics.RigidBodyState;

/** Connects a child body to its parent in a {@link first.lib.physics.RobotMassModel}. */
public interface Joint {
  /** The body this joint attaches to its parent. */
  RigidBody childBody();

  /**
   * Child's absolute state given the parent's absolute state and joint variables.
   *
   * @throws IllegalArgumentException if {@code js.q()} is outside the joint's limits
   */
  RigidBodyState childState(RigidBodyState parent, JointState js);
}
