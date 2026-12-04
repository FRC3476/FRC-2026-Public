package frc.robot.subsystems.shooter;

import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.util.Units;
import frc.robot.Constants;
import frc.robot.game_util.FieldConstants;

public class LUTData {
    // we measured straightOn to the hub for distances less than 100 inches
    private static final double straightOnOffset = (FieldConstants.hubWidth / 2)
            + (Constants.robotWidthWithBumpers / 2)
            + ShooterConstants.robotToShooterMeters
                    .getNorm(); // Norm is nonNegative so we add on to distance instead of subtracting.
    // for distances more than 100 inches they had to be measured diagonally
    private static final double diagonalOffset = ((FieldConstants.hubWidth / 2) * Math.sqrt(2))
            + (Constants.robotWidthWithBumpers / 2)
            + ShooterConstants.robotToShooterMeters.getNorm();

    public static ConstantShootingValues[] kShootingValues;
    public static ConstantShootingValues[] kPassingValues;
    private static final double newFuelConstant = 45;

    static {
        final InterpolatingDoubleTreeMap timeTable = new InterpolatingDoubleTreeMap();
        timeTable.put(Units.inchesToMeters(6) + straightOnOffset, 0.854);
        timeTable.put(Units.inchesToMeters(18) + straightOnOffset, 0.733);
        timeTable.put(Units.inchesToMeters(48) + straightOnOffset, 0.714);
        timeTable.put(Units.inchesToMeters(53) + straightOnOffset, 0.748);
        timeTable.put(Units.inchesToMeters(90) + straightOnOffset, 0.879);
        timeTable.put(Units.inchesToMeters(101) + diagonalOffset, 0.809);
        timeTable.put(Units.inchesToMeters(116) + diagonalOffset, 1.005);
        timeTable.put(Units.inchesToMeters(145) + diagonalOffset, 1.237);

        kShootingValues =
                new ConstantShootingValues // SANDSPIT
                        [] { // distance (m), flywheel (RPM -> rad/s), hood angle (deg -> rad), TOF (s)
                    // feeder is at 2750 rpm
                    new ConstantShootingValues(
                            1.444,
                            Units.rotationsPerMinuteToRadiansPerSecond(1950 + newFuelConstant - 20),
                            Units.degreesToRadians(76),
                            timeTable.get(1.060)), // SS2 Tuned
                    //
                    new ConstantShootingValues(
                            2.008,
                            Units.rotationsPerMinuteToRadiansPerSecond(2150 + newFuelConstant - 20),
                            Units.degreesToRadians(74),
                            timeTable.get(1.167)), // SS2 Tuned
                    //
                    new ConstantShootingValues(
                            2.6,
                            Units.rotationsPerMinuteToRadiansPerSecond(2240),
                            Units.degreesToRadians(70),
                            timeTable.get(1.185)), // SS2 Tuned
                    //
                    new ConstantShootingValues(
                            2.75,
                            Units.rotationsPerMinuteToRadiansPerSecond(2235),
                            Units.degreesToRadians(65),
                            timeTable.get(1.185) // SS2 Tuned
                            ),
                    new ConstantShootingValues(
                            3,
                            Units.rotationsPerMinuteToRadiansPerSecond(2250),
                            Units.degreesToRadians(60),
                            timeTable.get(1.199)), // SS2 Tuned
                    //
                    new ConstantShootingValues(
                            3.5,
                            Units.rotationsPerMinuteToRadiansPerSecond(2350),
                            Units.degreesToRadians(60), // SS2 Tuned
                            timeTable.get(1.308)),
                    //
                    new ConstantShootingValues(
                            4.0,
                            Units.rotationsPerMinuteToRadiansPerSecond(2450),
                            Units.degreesToRadians(56), // SS2 Tuned
                            timeTable.get(1.264)),
                    // 4.44m (~178 in)
                    new ConstantShootingValues(
                            4.5,
                            Units.rotationsPerMinuteToRadiansPerSecond(2550),
                            Units.degreesToRadians(54),
                            timeTable.get(1.338)),
                    // 5.287m (~208 in)
                    new ConstantShootingValues(
                            5.09,
                            Units.rotationsPerMinuteToRadiansPerSecond(2910 + newFuelConstant + 20),
                            Units.degreesToRadians(56),
                            timeTable.get(1.381)),
                };

        kPassingValues = new ConstantShootingValues[] {
            new ConstantShootingValues(
                    Units.inchesToMeters(140),
                    Units.rotationsPerMinuteToRadiansPerSecond(1900),
                    HoodConstants.kForwardLimitRads + Units.degreesToRadians(5),
                    0),
            new ConstantShootingValues(
                    Units.inchesToMeters(102),
                    Units.rotationsPerMinuteToRadiansPerSecond(2000),
                    HoodConstants.kForwardLimitRads + Units.degreesToRadians(5),
                    0),
            new ConstantShootingValues(
                    Units.inchesToMeters(176),
                    Units.rotationsPerMinuteToRadiansPerSecond(2200),
                    HoodConstants.kForwardLimitRads + Units.degreesToRadians(5),
                    0),
            new ConstantShootingValues(
                    Units.inchesToMeters(251),
                    Units.rotationsPerMinuteToRadiansPerSecond(2500),
                    HoodConstants.kForwardLimitRads + Units.degreesToRadians(5),
                    0),
        };
    }

    public record ConstantShootingValues(
            double distance, double flywheelRadPS, double hoodRad, double timeOfFlight_SEC) {}
}
