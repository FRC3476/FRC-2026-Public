package first.lib.physics.joints;

/** Joint position, velocity and acceleration (m, m/s, m/s² for prismatic; rad, rad/s, rad/s² for revolute). */
public record JointState(double q, double qd, double qdd) {

  /** At the zero position, stationary. Used for fixed joints. */
  public static final JointState ZERO = new JointState(0, 0, 0);

  /** A joint held stationary at position q. */
  public static JointState at(double q) {
    return new JointState(q, 0, 0);
  }
}
