package first.lib.physics;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N3;

/**
 * A rigid body's absolute pose, velocity and acceleration at one instant, all in world coordinates, plus the point
 * kinematics and the dynamics (net and support wrenches) that follow from them. Immutable.
 *
 * <p>
 * The "net" quantities are what the body's motion requires (m a, I α + ω × I ω), without gravity. The "support"
 * quantities add gravity back: they are what the floor (or whatever holds the body up) must supply.
 */
public class RigidBodyState {
  /** The body's mass properties. */
  public final RigidBody body;
  /** Pose of the body frame in the world (body frame -> world). */
  public final Pose3d worldPose;
  /** Velocity of the body-frame origin, world frame, m/s. */
  public final Translation3d originVel;
  /** Acceleration of the body-frame origin, world frame, m/s². */
  public final Translation3d originAccel;
  /** Absolute angular velocity, world frame, rad/s. */
  public final Translation3d omega;
  /** Absolute angular acceleration, world frame, rad/s². */
  public final Translation3d alpha;

  /** From the kinematics of the body-frame origin. All vectors are in the world frame. */
  public RigidBodyState(RigidBody body, Pose3d worldPose, Translation3d originVel,
      Translation3d originAccel, Translation3d omega, Translation3d alpha) {
    this.body = body;
    this.worldPose = worldPose;
    this.originVel = originVel;
    this.originAccel = originAccel;
    this.omega = omega;
    this.alpha = alpha;
  }

  /**
   * Build from the kinematics of some body-fixed point (e.g. the joint origin) instead of the body-frame origin.
   *
   * @param worldPose pose of the body frame in the world
   * @param point world position of the body-fixed point
   * @param vPoint velocity of that point, world frame
   * @param aPoint acceleration of that point, world frame
   * @param omega absolute angular velocity, world frame
   * @param alpha absolute angular acceleration, world frame
   */
  public static RigidBodyState atPoint(RigidBody body, Pose3d worldPose, Translation3d point,
      Translation3d vPoint, Translation3d aPoint, Translation3d omega, Translation3d alpha) {
    Translation3d r = worldPose.getTranslation().minus(point); // vector from point to world position
    // velocity of the point plus rotation about the fixed point
    Translation3d vO = vPoint.plus(PhysUtil.cross(omega, r));
    Translation3d aO = aPoint // acceleration of the point
        .plus(PhysUtil.cross(alpha, r)) // tangential acceleration about the fixed point
        .plus(PhysUtil.cross(omega, PhysUtil.cross(omega, r))); // centripetal acceleration
    return new RigidBodyState(body, worldPose, vO, aO, omega, alpha);
  }

  // ---- rigid-body point kinematics ----

  /** Velocity of the point rigidly attached to this body that is currently at world position p. */
  public Translation3d velocityAt(Translation3d p) {
    Translation3d r = p.minus(worldPose.getTranslation());
    // velocity of the point plus rotation about the body origin
    return originVel.plus(PhysUtil.cross(omega, r));
  }

  /** Acceleration of the point rigidly attached to this body that is currently at world position p. */
  public Translation3d accelerationAt(Translation3d p) {
    Translation3d r = p.minus(worldPose.getTranslation());
    return originAccel // acceleration of body origin
        .plus(PhysUtil.cross(alpha, r)) // tangential acceleration about the world position
        .plus(PhysUtil.cross(omega, PhysUtil.cross(omega, r))); // centripetal acceleration
  }

  // ---- COM quantities ----

  /** World position of this body's center of mass. */
  public Translation3d comWorld() {
    return worldPose.getTranslation().plus(body.comBody.rotateBy(worldPose.getRotation()));
  }

  /** Velocity of this body's center of mass, world frame. */
  public Translation3d comVelocity() {
    return velocityAt(comWorld());
  }

  /** Acceleration of this body's center of mass, world frame. */
  public Translation3d comAcceleration() {
    return accelerationAt(comWorld());
  }

  /** World-frame inertia tensor about this body's COM: R * I_body * R^T. */
  public Matrix<N3, N3> inertiaWorld() {
    Matrix<N3, N3> r = worldPose.getRotation().toMatrix();
    return r.times(body.inertiaBody).times(r.transpose());
  }

  // ---- dynamics (gravity NOT included; the d'Alembert inertial wrench is the negation of these) ----

  /** Linear momentum m v_com, world frame. */
  public Translation3d linearMomentum() {
    return comVelocity().times(body.massKg);
  }

  /** Angular momentum about the COM, I_world ω, world frame. */
  public Translation3d angularMomentumAboutCom() {
    double[] r = rotationRowMajor();
    return inertiaWorldTimes(r, omega);
  }

  /** Net force the body's motion requires: m * a_com. */
  public Translation3d netForce() {
    return comAcceleration().times(body.massKg);
  }

  /** Net moment about the COM required by the motion: I α + ω × (I ω). */
  public Translation3d netMomentAboutCom() {
    double[] r = rotationRowMajor();
    Translation3d iw = inertiaWorldTimes(r, omega);
    return inertiaWorldTimes(r, alpha).plus(PhysUtil.cross(omega, iw));
  }

  /** The body-to-world rotation matrix, row-major, from the pose's quaternion (no matrix objects). */
  private double[] rotationRowMajor() {
    var q = worldPose.getRotation().getQuaternion();
    double w = q.getW(), x = q.getX(), y = q.getY(), z = q.getZ();
    return new double[] {
        1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
        2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
        2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)};
  }

  /** {@code inertiaWorld() * v} as R (I_body (R^T v)), without building the world tensor. */
  private Translation3d inertiaWorldTimes(double[] r, Translation3d v) {
    double vx = v.getX(), vy = v.getY(), vz = v.getZ();
    double bx = r[0] * vx + r[3] * vy + r[6] * vz; // R^T v
    double by = r[1] * vx + r[4] * vy + r[7] * vz;
    double bz = r[2] * vx + r[5] * vy + r[8] * vz;
    double[] i = body.inertiaRowMajor;
    double cx = i[0] * bx + i[1] * by + i[2] * bz;
    double cy = i[3] * bx + i[4] * by + i[5] * bz;
    double cz = i[6] * bx + i[7] * by + i[8] * bz;
    return new Translation3d(r[0] * cx + r[1] * cy + r[2] * cz, r[3] * cx + r[4] * cy + r[5] * cz,
        r[6] * cx + r[7] * cy + r[8] * cz);
  }

  /** Net moment the motion requires about an arbitrary world point: M_com + (r_com - p) × F (gravity not included). */
  public Translation3d netMomentAbout(Translation3d point) {
    Translation3d lever = comWorld().minus(point);
    return netMomentAboutCom().plus(PhysUtil.cross(lever, netForce()));
  }

  // ---- support wrench: what the floor must supply to produce this body's motion ----

  /** Force the support must supply to this body: m(a_com - g), world frame. */
  public Translation3d supportForce() {
    return comAcceleration().minus(PhysUtil.GRAVITY_ACCEL).times(body.massKg);
  }

  /** Moment about world point {@code point} the support must supply: net moment minus gravity's moment. */
  public Translation3d supportMomentAbout(Translation3d point) {
    Translation3d lever = comWorld().minus(point);
    Translation3d gravityForce = PhysUtil.GRAVITY_ACCEL.times(body.massKg);
    return netMomentAbout(point).minus(PhysUtil.cross(lever, gravityForce));
  }
}
