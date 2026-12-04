package first.lib.physics;

import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.Nat;

/** Small 3D vector and matrix helpers shared by the rigid-body code. */
public final class PhysUtil {
  /** Gravitational acceleration in the world frame (+z up), m/s². */
  public static final Translation3d GRAVITY_ACCEL = new Translation3d(0, 0, -9.81);

  private PhysUtil() {}

  // WPILib matrices are mutable, so these return a fresh instance on every call.

  /** A new 3x3 identity matrix. */
  public static Matrix<N3, N3> E3() {
    return Matrix.eye(Nat.N3());
  }

  /** A new 3x3 zero matrix. */
  public static Matrix<N3, N3> MZERO() {
    return new Matrix<>(Nat.N3(), Nat.N3());
  }

  /**
   * The unit z axis of a frame with orientation {@code r}, expressed in the outer frame (e.g. a joint's axis in world
   * coordinates).
   */
  public static Translation3d rotatedZAxis(Rotation3d r) {
    return new Translation3d(0, 0, 1).rotateBy(r);
  }

  /** a × b. (WPILib's Translation3d.cross returns a Vector.) */
  public static Translation3d cross(Translation3d a, Translation3d b) {
    return new Translation3d(
        a.getY() * b.getZ() - a.getZ() * b.getY(),
        a.getZ() * b.getX() - a.getX() * b.getZ(),
        a.getX() * b.getY() - a.getY() * b.getX());
  }

  /** m · v. */
  public static Translation3d times(Matrix<N3, N3> m, Translation3d v) {
    return new Translation3d(
        m.get(0, 0) * v.getX() + m.get(0, 1) * v.getY() + m.get(0, 2) * v.getZ(),
        m.get(1, 0) * v.getX() + m.get(1, 1) * v.getY() + m.get(1, 2) * v.getZ(),
        m.get(2, 0) * v.getX() + m.get(2, 1) * v.getY() + m.get(2, 2) * v.getZ());
  }

  /** The outer product a bᵀ, a new 3x3 matrix with entries {@code a_i * b_j}. */
  public static Matrix<N3, N3> outer(Translation3d a, Translation3d b) {
    return MatBuilder.fill(Nat.N3(), Nat.N3(),
        a.getX() * b.getX(), a.getX() * b.getY(), a.getX() * b.getZ(),
        a.getY() * b.getX(), a.getY() * b.getY(), a.getY() * b.getZ(),
        a.getZ() * b.getX(), a.getZ() * b.getY(), a.getZ() * b.getZ());
  }
}
