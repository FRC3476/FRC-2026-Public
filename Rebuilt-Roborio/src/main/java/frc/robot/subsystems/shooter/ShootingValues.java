package frc.robot.subsystems.shooter;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.Constants;
import frc.robot.game_util.FieldConstants;
import frc.robot.subsystems.shooter.LUTData.ConstantShootingValues;
import java.util.Arrays;
import org.littletonrobotics.junction.Logger;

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
        return new ShootingValues(
                kFlywheelPassingMap.get(distance).doubleValue(),
                kHoodPassingMap.get(distance).doubleValue());
    }

    public static ShootingValues calculateShootingParameters(Translation2d shooterTranslation) {
        double distance;

        if (DriverStation.getAlliance().isPresent()) {
            if (DriverStation.getAlliance().get() == Alliance.Blue) {
                distance = FieldConstants.Hub.blueHubCenter2d.getDistance(shooterTranslation);
            } else {
                distance = FieldConstants.Hub.redHubCenter2d.getDistance(shooterTranslation);
            }
        } else {
            return new ShootingValues(0, 0); // if we don't have any alliance selected we don't do anything.
        }

        Logger.recordOutput("ShootingManager/distanceUsed", distance);
        return new ShootingValues(
                kFlywheelMap.get(distance).doubleValue(), kHoodMap.get(distance).doubleValue());
        // Placeholder for actual calculation logic
        // We take the robot pose and target stuff and then we calculate values
        // this function should ONLY do calculations, not setting any values
    }

    private static Translation2d newVirtualHub = new Translation2d();
    private static final Pose2d[] virtualHubIterations = new Pose2d[ShooterConstants.maxTOFIterations];
    private static final double[] distanceIterations = new double[ShooterConstants.maxTOFIterations];
    private static final double[] tofIterations = new double[ShooterConstants.maxTOFIterations];

    public static ShootingValues calculateOTMShootingParameters(
            Translation2d shooterTranslation, Translation2d shooterVelocity) {

        Translation2d hubTranslation;
        Translation2d virtualHub;
        double distance;
        double TOF;
        Translation2d hubDelta;

        boolean canShoot = false;

        Arrays.fill(virtualHubIterations, Pose2d.kZero);
        Arrays.fill(distanceIterations, 0);
        Arrays.fill(tofIterations, 0);
        if (DriverStation.getAlliance().isPresent()) {
            if (DriverStation.getAlliance().get() == Alliance.Blue) {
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
        if (Constants.fullLogging)
            Logger.recordOutput("ShooterManager/hubTranslation", new Pose2d(virtualHub, Rotation2d.kZero));

        // mechA method

        for (int i = 0; i < ShooterConstants.maxTOFIterations; i++) {
            hubDelta = shooterVelocity.times(TOF).times(-1);
            newVirtualHub = hubTranslation.plus(hubDelta);
            // slightly include old hub position to converge if bouncing between two poses
            newVirtualHub = virtualHub
                    .times(1 - ShooterConstants.convergenceRatio)
                    .plus(newVirtualHub.times(ShooterConstants.convergenceRatio));
            distanceIterations[i] = virtualHub.minus(newVirtualHub).getNorm();
            if (virtualHub.minus(newVirtualHub).getNorm() < ShooterConstants.virtualHubEndingToleranceMeters) {
                canShoot = true;
                break;
            }
            virtualHub = newVirtualHub;
            virtualHubIterations[i] = new Pose2d(virtualHub, Rotation2d.kZero);
            distance = newVirtualHub.getDistance(shooterTranslation);
            TOF = kTOFMap.get(distance).doubleValue();
            tofIterations[i] = TOF;
        }

        // this is CLOCKWORK method (newton's Method)

        // double goalVelo = goalVelo(shooterVelocity, hubTranslation, shooterTranslation);
        // for (int i = 0; i < ShooterConstants.maxTOFIterations; i++) {
        //     distance = distance - (velocityFunction(distance, goalVelo) / velocityDerivative(distance));
        //     distanceIterations[i] = distance;
        //     tofIterations[i] = kTOFMap.get(distance);
        // }
        // hubDelta = shooterVelocity.times(kTOFMap.get(distance)).times(-1);
        // newVirtualHub = hubTranslation.plus(hubDelta);

        // Logger.recordOutput("ShooterManager/virtualHubIterations", virtualHubIterations);
        if (Constants.fullLogging) Logger.recordOutput("ShooterManager/distanceIterations", distanceIterations);
        Logger.recordOutput("ShooterManager/tofIterations", tofIterations);
        // Logger.recordOutput("ShooterManager/finalHubTranslation", new Pose2d(virtualHub, Rotation2d.kZero));
        Logger.recordOutput("ShooterManager/finalHubPose", new Pose2d(newVirtualHub, Rotation2d.kZero));
        return new ShootingValues(
                kFlywheelMap.get(distance).doubleValue(), kHoodMap.get(distance).doubleValue(), canShoot);
    }

    public static ShootingValues calculateBasedonDistance(double distance) {
        return new ShootingValues(
                kFlywheelMap.get(distance).doubleValue(), kHoodMap.get(distance).doubleValue(), true);
    }

    private static double goalVelo(Translation2d robotVelo, Translation2d hubPosition, Translation2d robotPosition) {
        Translation2d defaultVelocity = hubPosition
                .minus(robotPosition)
                .div(kTOFMap.get(hubPosition.minus(robotPosition).getNorm()));
        return defaultVelocity.minus(robotVelo).getNorm();
    }

    private static double velocityFunction(double distance, double goalVelo) {
        double tof = kTOFMap.get(distance);
        // f(x) = x/tof(x) - (d_0/tof(d_0) - v)
        return (distance / tof) - goalVelo;
    }

    private static double velocityDerivative(double distance) {
        double tof = kTOFMap.get(distance);
        return (tof - distance * tofDerivative(distance) / Math.pow(tof, 2));
    }

    private static double tofDerivative(double distance) {
        double tof_plus = kTOFMap.get(distance + ShooterConstants.kTOFDerivativeEpsilon);
        double tof_minus = kTOFMap.get(distance - ShooterConstants.kTOFDerivativeEpsilon);

        return (tof_plus - tof_minus) / (2 * ShooterConstants.kTOFDerivativeEpsilon);
    }

    // private static double flywheelSpeedToProjectileSpeed(double flywheelRadPS) {
    //     // TODO: make this more accurate
    //     return flywheelRadPS * ShooterConstants.kFlywheelRadiusMeters * 0.7;
    // }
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
