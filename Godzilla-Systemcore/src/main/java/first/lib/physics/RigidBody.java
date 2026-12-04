package first.lib.physics;

import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.Nat;

/**
 * Immutable mass properties of one rigid body, in the body's own frame. Shape formulas follow
 * https://en.wikipedia.org/wiki/List_of_moments_of_inertia.
 *
 * <p>
 * The shape factories describe uniform-density solids centered on {@code comBody} with their axes along the body-frame
 * axes. Combine them with {@link #combineWith} and {@link #remove}, or move them with {@link #transformedBy}.
 */
public class RigidBody {
  /** Mass, kg. */
  public final double massKg;
  /** Center of mass in the body frame (for a jointed body, the frame whose origin is on the joint axis), meters. */
  public final Translation3d comBody;
  /** Inertia tensor about {@link #comBody}, along the body-frame axes, kg*m^2. Treat as read-only. */
  public final Matrix<N3, N3> inertiaBody;
  final double[] inertiaRowMajor; // inertiaBody's entries, for allocation-free products (RigidBodyState)

  private RigidBody(double massKg, Translation3d comBody, Matrix<N3, N3> inertiaBody) {
    this.massKg = massKg;
    this.comBody = comBody;
    this.inertiaBody = inertiaBody;
    this.inertiaRowMajor = new double[9];
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++)
        inertiaRowMajor[3 * i + j] = inertiaBody.get(i, j);
  }

  /**
   * Build from CAD inertia-tensor entries (kg*m^2) about the center of mass, along the body-frame axes.
   *
   * <p>
   * The entries are used as given, matching Onshape's mass-properties tensor, whose off-diagonal entries are already
   * negated ({@code Ixy = -∫xy dm}). SolidWorks instead reports products of inertia {@code Pxy = +∫xy dm}; pass
   * {@code -Pxy}, {@code -Pxz}, {@code -Pyz} for those.
   *
   * @param massKg mass
   * @param comBody center of mass in the body frame, meters
   */
  public static RigidBody fromCad(double massKg, Translation3d comBody,
      double ixxKgMetersSquared, double iyyKgMetersSquared, double izzKgMetersSquared,
      double ixyKgMetersSquared, double ixzKgMetersSquared, double iyzKgMetersSquared) {
    Matrix<N3, N3> I = MatBuilder.fill(Nat.N3(), Nat.N3(),
        ixxKgMetersSquared, ixyKgMetersSquared, ixzKgMetersSquared,
        ixyKgMetersSquared, iyyKgMetersSquared, iyzKgMetersSquared,
        ixzKgMetersSquared, iyzKgMetersSquared, izzKgMetersSquared);
    return new RigidBody(massKg, comBody, I);
  }

  /** A point mass at {@code comBody} (zero inertia about its own center). */
  public static RigidBody pointMass(double massKg, Translation3d comBody) {
    return new RigidBody(massKg, comBody, PhysUtil.MZERO());
  }

  /** A solid sphere centered on {@code comBody}. */
  public static RigidBody sphere(double massKg, Translation3d comBody, double radiusMeters) {
    return fromCad(massKg, comBody,
        2 * massKg / 5 * (radiusMeters * radiusMeters),
        2 * massKg / 5 * (radiusMeters * radiusMeters),
        2 * massKg / 5 * (radiusMeters * radiusMeters),
        0, 0, 0);
  }

  /** A thin spherical shell centered on {@code comBody}. */
  public static RigidBody hollowSphere(double massKg, Translation3d comBody, double radiusMeters) {
    return fromCad(massKg, comBody,
        2 * massKg / 3 * (radiusMeters * radiusMeters),
        2 * massKg / 3 * (radiusMeters * radiusMeters),
        2 * massKg / 3 * (radiusMeters * radiusMeters),
        0, 0, 0);
  }

  /** A solid cylinder centered on {@code comBody}, with its length along the body z axis. */
  public static RigidBody cylinder(double massKg, Translation3d comBody, double lengthMeters, double radiusMeters) {
    return fromCad(massKg, comBody,
        massKg / 12 * (3 * radiusMeters * radiusMeters + lengthMeters * lengthMeters),
        massKg / 12 * (3 * radiusMeters * radiusMeters + lengthMeters * lengthMeters),
        massKg / 2 * (radiusMeters * radiusMeters),
        0, 0, 0);
  }

  /** A thick-walled cylindrical tube centered on {@code comBody}, with its length along the body z axis. */
  public static RigidBody cylindricalTube(double massKg, Translation3d comBody, double lengthMeters,
      double outerRadiusMeters,
      double innerRadiusMeters) {
    double ri2ro2 = innerRadiusMeters * innerRadiusMeters + outerRadiusMeters * outerRadiusMeters;
    return fromCad(massKg, comBody,
        massKg / 12 * (3 * ri2ro2 + lengthMeters * lengthMeters),
        massKg / 12 * (3 * ri2ro2 + lengthMeters * lengthMeters),
        massKg / 2 * (ri2ro2),
        0, 0, 0);
  }

  /** A solid box centered on {@code comBody}, with its edges along the body axes. */
  public static RigidBody box(double massKg, Translation3d comBody, double xHeightMeters, double yWidthMeters,
      double zLengthMeters) {
    return fromCad(massKg, comBody,
        massKg / 12 * (yWidthMeters * yWidthMeters + zLengthMeters * zLengthMeters),
        massKg / 12 * (xHeightMeters * xHeightMeters + zLengthMeters * zLengthMeters),
        massKg / 12 * (xHeightMeters * xHeightMeters + yWidthMeters * yWidthMeters),
        0, 0, 0);
  }

  /**
   * A rectangular box tube centered on {@code comBody}, with its hollow along the body z axis (open ends).
   *
   * @param massKg mass of the tube itself (not of the solid bounding box)
   * @param thicknessMeters wall thickness, in (0, min(xHeightMeters, yWidthMeters) / 2]
   * @throws IllegalArgumentException if the thickness is out of range
   */
  public static RigidBody boxTube(double massKg, Translation3d comBody, double xHeightMeters, double yWidthMeters,
      double zLengthMeters,
      double thicknessMeters) {
    if (!(thicknessMeters > 0) || 2 * thicknessMeters > Math.min(xHeightMeters, yWidthMeters)) {
      throw new IllegalArgumentException(
          "boxTube thicknessMeters must be in (0, min(xHeightMeters, yWidthMeters) / 2], got " + thicknessMeters);
    }
    double boundingVolume = xHeightMeters * yWidthMeters * zLengthMeters;
    double innerHeight = xHeightMeters - 2 * thicknessMeters;
    double innerWidth = yWidthMeters - 2 * thicknessMeters;
    double volume = boundingVolume - innerHeight * innerWidth * zLengthMeters;
    return box(massKg * boundingVolume / volume, comBody, xHeightMeters, yWidthMeters, zLengthMeters)
        .remove(box(massKg * (boundingVolume - volume) / volume, comBody, innerHeight, innerWidth, zLengthMeters));
  }

  /**
   * A solid tetrahedron defined by four body-frame corner positions. Exact: a uniform tetrahedron has the same mass
   * properties as 4/5 of its mass at the centroid plus 1/20 at each corner.
   */
  public static RigidBody tetrahedron(double massKg, Translation3d corner1, Translation3d corner2,
      Translation3d corner3,
      Translation3d corner4) {
    return pointMass(4 * massKg / 5, corner1.plus(corner2).plus(corner3).plus(corner4).div(4))
        .combineWith(pointMass(massKg / 20, corner1))
        .combineWith(pointMass(massKg / 20, corner2))
        .combineWith(pointMass(massKg / 20, corner3))
        .combineWith(pointMass(massKg / 20, corner4));
  }

  /**
   * Scalar moment of inertia about an axis through the body-frame origin.
   *
   * @param axisDir axis direction in the body frame; need not be normalized, must be nonzero
   */
  public double inertiaAboutAxisKgMetersSquared(Translation3d axisDir) {
    Translation3d u = axisDir.div(axisDir.getNorm());
    Matrix<N3, N3> I = parallelAxisTo(Translation3d.ZERO);
    return PhysUtil.times(I, u).dot(u);
  }

  /**
   * Remove a rigid body (e.g. a cutout) from this one. Both must be in the same body frame.
   *
   * @throws IllegalArgumentException if the removed mass is negative or exceeds this body's mass
   */
  public RigidBody remove(RigidBody other) {
    if (!(other.massKg >= 0) || other.massKg > this.massKg) {
      throw new IllegalArgumentException(
          "cannot remove massKg " + other.massKg + " from a body of massKg " + this.massKg);
    }
    double m = this.massKg - other.massKg;
    Translation3d com = weightedCom(this.massKg, this.comBody, -other.massKg, other.comBody);
    Matrix<N3, N3> I = this.parallelAxisTo(com).minus(other.parallelAxisTo(com));
    return new RigidBody(m, com, I);
  }

  /** Combine two bodies rigidly fixed together. Both must be in the same body frame (see {@link #transformedBy}). */
  public RigidBody combineWith(RigidBody other) {
    double m = this.massKg + other.massKg;
    Translation3d com = weightedCom(this.massKg, this.comBody, other.massKg, other.comBody);
    Matrix<N3, N3> I = this.parallelAxisTo(com).plus(other.parallelAxisTo(com));
    return new RigidBody(m, com, I);
  }

  /** Mass-weighted mean of two points; the first point if the total mass is zero (e.g. removing a whole body). */
  private static Translation3d weightedCom(double m1, Translation3d p1, double m2, Translation3d p2) {
    double m = m1 + m2;
    return m == 0 ? p1 : p1.times(m1).plus(p2.times(m2)).div(m);
  }

  /** This body's inertia tensor shifted (parallel-axis theorem) to a new reference point, same body-frame axes. */
  public Matrix<N3, N3> parallelAxisTo(Translation3d point) {
    Translation3d r = comBody.minus(point);
    Matrix<N3, N3> rrOuter = PhysUtil.outer(r, r);
    Matrix<N3, N3> shift = PhysUtil.E3().times(r.dot(r)).minus(rrOuter).times(massKg);
    return inertiaBody.plus(shift);
  }

  /** Re-express this body in another frame. {@code transform} is the pose of this body's frame in the new frame. */
  public RigidBody transformedBy(Transform3d transform) {
    Matrix<N3, N3> r = transform.getRotation().toMatrix();
    Translation3d com = transform.getTranslation().plus(comBody.rotateBy(transform.getRotation()));
    return new RigidBody(massKg, com, r.times(inertiaBody).times(r.transpose()));
  }

}
