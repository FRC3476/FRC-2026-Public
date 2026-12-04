package first.lib.orangeswerve;

import org.wpilib.math.geometry.Translation3d;

import first.lib.physics.PhysUtil;
import first.lib.physics.RobotMassModel.Snapshot;

/**
 * The wrench the floor must supply, in contact-plane coordinates (chassis x, y; z along the plane normal): the force,
 * and the moment about the plane origin (the point under the chassis body origin).
 *
 * <p>
 * The stability and traction checks depend on the robot's motion only through this wrench, and it is exactly affine in
 * the chassis acceleration scale s: velocities are fixed within a cycle, and every acceleration term (including I·α and
 * the joint transport terms) is linear in the chassis a and α. So two model evaluations, at s = 0 and s = 1, give the
 * wrench at any s through {@link #interpolate}.
 *
 * @param force force the floor must supply, newtons, contact-plane axes
 * @param moment moment the floor must supply about the plane origin, newton-meters, contact-plane axes
 */
public record SupportWrench(Translation3d force, Translation3d moment) {
  /** The support wrench of a model snapshot, expressed on the given contact plane. */
  public static SupportWrench of(Snapshot snap, FloorFrame floor) {
    return new SupportWrench(
        floor.toChassis(snap.supportForce()),
        floor.toChassis(snap.supportMomentAbout(floor.planePoint(0, 0))));
  }

  /** this + s (end - this). Exact for the support wrench at acceleration scale s, given the wrenches at 0 and 1. */
  public SupportWrench interpolate(SupportWrench end, double s) {
    return new SupportWrench(
        force.plus(end.force.minus(force).times(s)),
        moment.plus(end.moment.minus(moment).times(s)));
  }

  /** Moment about the plane point (x, y): M_P = M_O - P × F. */
  public Translation3d momentAbout(double xMeters, double yMeters) {
    return moment.minus(PhysUtil.cross(new Translation3d(xMeters, yMeters, 0), force));
  }
}
