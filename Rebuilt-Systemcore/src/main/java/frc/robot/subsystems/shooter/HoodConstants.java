package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.config.ConfigConstants;
import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.SubsystemUnit;
import frc.lib.subsystems.TalonFXMotorType;
import frc.lib.subsystems.real.ServoMotorSubsystemConfig;
import org.wpilib.math.util.Units;

public class HoodConstants {
  public static final ServoMotorSubsystemConfig kHoodConfig = new ServoMotorSubsystemConfig();
  // ====CAN IDs====
  public static final int kHoodID = 43;
  // ====Tunable Constants====
  private static final double Tunable_Hood_kP = 500.0; // TODO: calibrate on Sandspit
  private static final double Tunable_Hood_kI = 0.0; // TODO: calibrate on Sandspit
  private static final double Tunable_Hood_kD = 20.0; // TODO: calibrate on Sandspit
  private static final double Tunable_Hood_kG = 0.0; // TODO: calibrate on Sandspit
  private static final double Tunable_Hood_kS = 0.51; // TODO: calibrate on Sandspit
  private static final double Tunable_Hood_kV = 0.0; // TODO: calibrate on Sandspit
  private static final double Tunable_Hood_kA = 0.0; // TODO: calibrate on Sandspit
  // ====Motion Magic====
  private static final double Tunable_Hood_Velo = 300;
  private static final double Tunable_Hood_Accel = 9999; // 9999 is the maximum value for this
  private static final double Tunable_Hood_Jerk =
      0; // 0 turns off jerk control. Jerk control evidently has issues.
  // ====MISC====
  private static final double kHoodMomentOfInertia = 0.001 / 100;
  private static final double kHoodCurrentLimitAmps = 20;
  private static final double kHoodStatorCurrentLimitAmps = 60;
  // ====ENCODER====
  private static final double kHoodMagnetOffset = -0.24755859375; // TODO: calibrate on Sandspit
  private static final double kHoodMagnetDiscontinuityPoint = 0.94; // TODO: calibrate on Sandspit
  // ====GEAR RATIOS====
  private static final double kRotorToHoodGearRatio = (9.0 / 40.0) * (18.0 / 40.0) * (10.0 / 160.0);
  private static final double kSensorToHoodGearRatio = kRotorToHoodGearRatio;
  private static final double kUnitsToHoodRatio =
      Units.rotationsToRadians(1); // CTRE stuff reports in mechanism rotations, we want radians
  private static final double kUnitToRotorOffsetUnits =
      Units.degreesToRadians(80); // TODO: calibrate on Sandspit
  // ====LIMITS====
  public static final double kForwardLimitRads = Units.degreesToRadians(35);
  public static final double kReverseLimitRads = Units.degreesToRadians(80);

  // ====MOTOR CONFIGS====
  private static final TalonFXConfiguration hoodFXConfig =
      new TalonFXConfiguration()
          .withSlot0(
              new Slot0Configs()
                  .withKP(Tunable_Hood_kP)
                  .withKI(Tunable_Hood_kI)
                  .withKD(Tunable_Hood_kD)
                  .withKG(Tunable_Hood_kG)
                  .withKS(Tunable_Hood_kS)
                  .withKV(Tunable_Hood_kV)
                  .withKA(Tunable_Hood_kA))
          .withFeedback(
              new FeedbackConfigs()
                  .withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor)
                  .withRotorToSensorRatio(1 / (kRotorToHoodGearRatio / kSensorToHoodGearRatio))
                  .withSensorToMechanismRatio(1 / kSensorToHoodGearRatio))
          .withMotionMagic(
              new MotionMagicConfigs()
                  .withMotionMagicCruiseVelocity(Tunable_Hood_Velo)
                  .withMotionMagicAcceleration(Tunable_Hood_Accel)
                  .withMotionMagicJerk(Tunable_Hood_Jerk))
          .withMotorOutput(
              new MotorOutputConfigs()
                  .withNeutralMode(NeutralModeValue.Brake)
                  .withInverted(InvertedValue.CounterClockwise_Positive))
          .withSoftwareLimitSwitch(
              new SoftwareLimitSwitchConfigs()
                  .withForwardSoftLimitEnable(true)
                  .withReverseSoftLimitEnable(true)
                  .withForwardSoftLimitThreshold(
                      Math.max(
                          ((kForwardLimitRads - kUnitToRotorOffsetUnits) / kUnitsToHoodRatio),
                          ((kReverseLimitRads - kUnitToRotorOffsetUnits) / kUnitsToHoodRatio)))
                  .withReverseSoftLimitThreshold(
                      Math.min(
                          ((kForwardLimitRads - kUnitToRotorOffsetUnits) / kUnitsToHoodRatio),
                          ((kReverseLimitRads - kUnitToRotorOffsetUnits) / kUnitsToHoodRatio))))
          .withCurrentLimits(
              new CurrentLimitsConfigs()
                  .withStatorCurrentLimitEnable(true)
                  .withStatorCurrentLimit(kHoodStatorCurrentLimitAmps)
                  .withSupplyCurrentLimitEnable(true)
                  .withSupplyCurrentLimit(kHoodCurrentLimitAmps));

  static {
    // ====MOTOR=====
    kHoodConfig.name = "Hood";
    kHoodConfig.unit = SubsystemUnit.RADIANS;
    kHoodConfig.talonCANID = new CANDeviceId(kHoodID, ConfigConstants.ROBOT_CONFIG.s1CANBus());
    kHoodConfig.fxConfig = hoodFXConfig;
    kHoodConfig.motorType = TalonFXMotorType.KRAKEN_X44_FOC;
    kHoodConfig.momentOfInertia = kHoodMomentOfInertia;
    kHoodConfig.unitToRotorRatio = kUnitsToHoodRatio;
    kHoodConfig.unitToRotorOffsetUnits = kUnitToRotorOffsetUnits;
  }

  public static final double kHoodStowedAngleRadians = Units.degreesToRadians(78);
  public static final double positionSetpointToleranceRadians = Units.degreesToRadians(1);
  public static final double stalledVelocityLimitRadiansPerSecond = 0.01;
  public static final double stalledCurrentLimitAmps = 10;
  public static final double zeroHoodVolts = 4.0;
  public static final double zeroHoodStartupSeconds = 0.2;
  public static final double zeroHoodDeadlineSeconds = 30;
  public static final double stalledDebounceSeconds = 0.1;

  /** Hood digital sensor on SystemCore Smart I/O port 0. Ports are numbered 0-5. */
  public static final int kSensorSmartIoChannel = 0;
}
