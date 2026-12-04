package first.robot.subsystems.shooter;

import java.util.Arrays;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;

import first.robot.gameutil.FieldConstants;
import first.robot.subsystems.shooter.LUTData.ConstantShootingValues;

public class ShootingValues {
  private double flywheelRadPS;
  private double hoodRad;
  private boolean canShoot;

  public ShootingValues(double flywheelRadPS, double hoodRad, boolean canShoot) {
    this.flywheelRadPS = flywheelRadPS;
    this.hoodRad = hoodRad;
    this.canShoot = canShoot;
  }

  public ShootingValues(double flywheelRadPS, double hoodRad) {
    this(flywheelRadPS, hoodRad, true);
  }

  public static InterpolatingDoubleTreeMap kFlywheelMap = new InterpolatingDoubleTreeMap();
  public static InterpolatingDoubleTreeMap kHoodMap = new InterpolatingDoubleTreeMap();
  public static InterpolatingDoubleTreeMap kTOFMap = new InterpolatingDoubleTreeMap();

  public static InterpolatingDoubleTreeMap kFlywheelPassingMap = new InterpolatingDoubleTreeMap();
  public static InterpolatingDoubleTreeMap kHoodPassingMap = new InterpolatingDoubleTreeMap();

  static {
    for (ConstantShootingValues pair : LUTData.kShootingValues) {
      kFlywheelMap.put(pair.distance(), pair.flywheelRadPS());
    }
    for (ConstantShootingValues pair : LUTData.kShootingValues) {
      kHoodMap.put(pair.distance(), pair.hoodRad());
    }
    for (ConstantShootingValues pair : LUTData.kShootingValues) {
      kTOFMap.put(pair.distance(), pair.timeOfFlight_SEC());
    }
    for (ConstantShootingValues pair : LUTData.kPassingValues) {
      kFlywheelPassingMap.put(pair.distance(), pair.flywheelRadPS());
    }
    for (ConstantShootingValues pair : LUTData.kPassingValues) {
      kHoodPassingMap.put(pair.distance(), pair.hoodRad());
    }
  }

  public static ShootingValues calculatePassingValues(Translation2d shooterTranslation, Translation2d target) {
    double distance = target.getDistance(shooterTranslation);

    Logger.recordOutput("ShootingManager/PassingDistanceUsed", distance);
    return new ShootingValues(kFlywheelPassingMap.get(distance).doubleValue(),
        kHoodPassingMap.get(distance).doubleValue());
  }

  public static ShootingValues calculateShootingParameters(Translation2d shooterTranslation) {
    double distance;

    if (MatchState.getAlliance().isPresent()) {
      if (MatchState.getAlliance().get() == Alliance.BLUE) {
        distance = FieldConstants.Hub.blueHubCenter2d.getDistance(shooterTranslation);
      } else {
        distance = FieldConstants.Hub.redHubCenter2d.getDistance(shooterTranslation);
      }
    } else {
      return new ShootingValues(0, 0); // if we don't have any alliance selected we don't do anything.
    }

    Logger.recordOutput("ShootingManager/distanceUsed", distance);
    return new ShootingValues(kFlywheelMap.get(distance).doubleValue(), kHoodMap.get(distance).doubleValue());
    // Placeholder for actual calculation logic
    // We take the robot pose and target stuff and then we calculate values
    // this function should ONLY do calculations, not setting any values
  }

  private static Translation2d newVirtualHub = new Translation2d();
  private static final Pose2d[] virtualHubIterations = new Pose2d[ShooterConstants.SOTM_MAX_TOF_ITERATIONS];
  private static final double[] distanceIterations = new double[ShooterConstants.SOTM_MAX_TOF_ITERATIONS];
  private static final double[] tofIterations = new double[ShooterConstants.SOTM_MAX_TOF_ITERATIONS];

  public static ShootingValues calculateOTMShootingParameters(Translation2d shooterTranslation,
      Translation2d shooterVelocity) {

    Translation2d hubTranslation;
    Translation2d virtualHub;
    double distance;
    double TOF;
    Translation2d hubDelta;

    boolean canShoot = false;

    Arrays.fill(virtualHubIterations, Pose2d.ZERO);
    Arrays.fill(distanceIterations, 0);
    Arrays.fill(tofIterations, 0);
    if (MatchState.getAlliance().isPresent()) {
      if (MatchState.getAlliance().get() == Alliance.BLUE) {
        hubTranslation = FieldConstants.Hub.blueHubCenter2d;
        distance = hubTranslation.getDistance(shooterTranslation);
      } else {
        hubTranslation = FieldConstants.Hub.redHubCenter2d;
        distance = hubTranslation.getDistance(shooterTranslation);
      }
    } else {
      return new ShootingValues(0, 0, false); // if we don't have any alliance selected we don't do anything.
    }

    TOF = kTOFMap.get(distance).doubleValue();
    virtualHub = hubTranslation;
    Logger.recordOutput("ShooterManager/hubTranslation", new Pose2d(virtualHub, Rotation2d.ZERO));

    // mechA method

    for (int i = 0; i < ShooterConstants.SOTM_MAX_TOF_ITERATIONS; i++) {
      hubDelta = shooterVelocity.times(TOF).times(-1);
      newVirtualHub = hubTranslation.plus(hubDelta);
      // slightly include old hub position to converge if bouncing between two poses
      newVirtualHub = virtualHub.times(1 - ShooterConstants.SOTM_CONVERGENCE_RATIO)
          .plus(newVirtualHub.times(ShooterConstants.SOTM_CONVERGENCE_RATIO));
      distanceIterations[i] = virtualHub.minus(newVirtualHub).getNorm();
      if (virtualHub.minus(newVirtualHub).getNorm() < ShooterConstants.SOTM_VIRTUAL_HUB_TOLERANCE_METERS) {
        canShoot = true;
        break;
      }
      virtualHub = newVirtualHub;
      virtualHubIterations[i] = new Pose2d(virtualHub, Rotation2d.ZERO);
      distance = newVirtualHub.getDistance(shooterTranslation);
      TOF = kTOFMap.get(distance).doubleValue();
      tofIterations[i] = TOF;
    }

    // this is CLOCKWORK method (newton's Method)

    // double goalVelo = goalVelo(shooterVelocity, hubTranslation, shooterTranslation);
    // for (int i = 0; i < ShooterConstants.maxTOFIterations; i++) {
    // distance = distance - (velocityFunction(distance, goalVelo) /
    // velocityDerivative(distance));
    // distanceIterations[i] = distance;
    // tofIterations[i] = kTOFMap.get(distance);
    // }
    // hubDelta = shooterVelocity.times(kTOFMap.get(distance)).times(-1);
    // newVirtualHub = hubTranslation.plus(hubDelta);

    // Logger.recordOutput("ShooterManager/virtualHubIterations", virtualHubIterations);
    Logger.recordOutput("ShooterManager/distanceIterations", distanceIterations);
    Logger.recordOutput("ShooterManager/tofIterations", tofIterations);
    // Logger.recordOutput("ShooterManager/finalHubTranslation", new Pose2d(virtualHub,
    // Rotation2d.ZERO));
    Logger.recordOutput("ShooterManager/finalHubPose", new Pose2d(newVirtualHub, Rotation2d.ZERO));
    return new ShootingValues(kFlywheelMap.get(distance).doubleValue(), kHoodMap.get(distance).doubleValue(), canShoot);
  }

  public static ShootingValues calculateBasedonDistance(double distance) {
    return new ShootingValues(kFlywheelMap.get(distance).doubleValue(), kHoodMap.get(distance).doubleValue(), true);
  }

  public static Translation2d getVirtualHub() {
    return newVirtualHub;
  }

  public double getFlywheelRadPS() {
    return flywheelRadPS;
  }

  public double getHoodRad() {
    return hoodRad;
  }

  public boolean getCanShoot() {
    return canShoot;
  }
}
