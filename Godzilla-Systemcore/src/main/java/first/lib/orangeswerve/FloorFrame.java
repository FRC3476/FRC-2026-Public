package first.lib.orangeswerve;

import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * The contact plane as seen from the world. rotation = full chassis orientation (world from chassis). The plane is the
 * chassis x-y plane, originHeightMeters below the chassis body origin. Absolute world z is irrelevant; only the
 * relative geometry matters.
 *
 * @param originWorld world position of the chassis body origin
 * @param rotation full chassis orientation, world from chassis
 * @param originHeightMeters height of the chassis body origin above the contact plane
 */
public record FloorFrame(Translation3d originWorld, Rotation3d rotation, double originHeightMeters) {
  /** World position of the contact-plane point at chassis-plane coords (x, y). */
  public Translation3d planePoint(double xMeters, double yMeters) {
    return originWorld.plus(new Translation3d(xMeters, yMeters, -originHeightMeters).rotateBy(rotation));
  }

  /** Re-express a world-frame vector (a direction, not a point) along the chassis axes. */
  public Translation3d toChassis(Translation3d worldVec) {
    return worldVec.rotateBy(rotation.inverse());
  }
}
