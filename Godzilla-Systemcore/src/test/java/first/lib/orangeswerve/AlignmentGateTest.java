package first.lib.orangeswerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;

import first.lib.orangeswerve.StabilityAwareRequest.AlignmentGate;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/** StabilityAwareRequest's alignment gate helpers (the gate's apply() wiring is covered by the agent sim traces). */
class AlignmentGateTest {
  static final AlignmentGate GATE = new AlignmentGate(Math.toRadians(15), Math.toRadians(45), 0.1, 0.3);
  static final Translation2d[] WHEELS = {new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3),
      new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3)};

  static Rotation2d[] all(double deg) {
    Rotation2d[] r = new Rotation2d[4];
    java.util.Arrays.fill(r, Rotation2d.fromDegrees(deg));
    return r;
  }

  @Test
  void atRestTheAimFollowsTheDemand() {
    ChassisVelocities rest = new ChassisVelocities();
    assertEquals(1.0, StabilityAwareRequest.aimBlend(rest, WHEELS, GATE), 1e-12);
    var aim = StabilityAwareRequest.aimVelocity(rest, new ChassisVelocities(0, 5, 0), 1.0, GATE);
    assertEquals(0.5, aim.vy, 1e-12); // 0.1 s of a 5 m/s^2 demand
    assertEquals(90, StabilityAwareRequest.wheelDirection(aim, WHEELS[0]).getDegrees(), 1e-9);
  }

  @Test
  void blendFadesOutWithWheelSpeed() {
    assertEquals(0.5, StabilityAwareRequest.aimBlend(new ChassisVelocities(0.15, 0, 0), WHEELS, GATE), 1e-12);
    assertEquals(0.0, StabilityAwareRequest.aimBlend(new ChassisVelocities(1.0, 0, 0), WHEELS, GATE), 1e-12);
    // spinning counts by the fastest wheel: 1 rad/s at 0.424 m is past 0.3 m/s
    assertEquals(0.0, StabilityAwareRequest.aimBlend(new ChassisVelocities(0, 0, 1.0), WHEELS, GATE), 1e-12);
  }

  @Test
  void scaleRampsOnTheWorstWheel() {
    var aimY = new ChassisVelocities(0, 0.5, 0);
    assertEquals(0.0, StabilityAwareRequest.alignmentScale(aimY, WHEELS, all(0), GATE), 1e-12); // 90 deg off
    assertEquals(1.0, StabilityAwareRequest.alignmentScale(aimY, WHEELS, all(80), GATE), 1e-12); // 10 deg
    assertEquals(0.5, StabilityAwareRequest.alignmentScale(aimY, WHEELS, all(60), GATE), 1e-12); // 30 deg
    // a wheel pointing the opposite way can drive in reverse: no error
    assertEquals(1.0, StabilityAwareRequest.alignmentScale(aimY, WHEELS, all(-90), GATE), 1e-12);
    // one bad wheel decides
    Rotation2d[] oneOff = all(90);
    oneOff[2] = Rotation2d.fromDegrees(45);
    assertEquals(0.0, StabilityAwareRequest.alignmentScale(aimY, WHEELS, oneOff, GATE), 1e-12);
    // nothing to aim at (at rest, no demand): no gating
    assertEquals(1.0, StabilityAwareRequest.alignmentScale(new ChassisVelocities(), WHEELS, all(0), GATE), 1e-12);
  }

  @Test
  void steerToAimKeepsTheSpeedComponent() {
    SwerveModuleVelocity[] kin = new SwerveModuleVelocity[4];
    for (int j = 0; j < 4; j++)
      kin[j] = new SwerveModuleVelocity(0.0, new Rotation2d()); // at rest WPILib keeps the old heading
    StabilityAwareRequest.steerToAim(kin, new ChassisVelocities(0, 0.5, 0), WHEELS);
    for (var k : kin) {
      assertEquals(90, k.angle.getDegrees(), 1e-9);
      assertEquals(0.0, k.velocity, 1e-12);
    }
    assertNull(StabilityAwareRequest.wheelDirection(new ChassisVelocities(), WHEELS[0]));
  }

  @Test
  void rejectsBadSettings() {
    assertThrows(IllegalArgumentException.class, () -> new AlignmentGate(0.5, 0.4, 0.1, 0.3));
    assertThrows(IllegalArgumentException.class, () -> new AlignmentGate(0.1, 2.0, 0.1, 0.3));
    assertThrows(IllegalArgumentException.class, () -> new AlignmentGate(0.1, 0.5, 0.0, 0.3));
  }
}
