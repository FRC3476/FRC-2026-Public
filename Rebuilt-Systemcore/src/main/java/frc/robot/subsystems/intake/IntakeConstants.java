package frc.robot.subsystems.intake;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TorqueCurrentConfigs;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import frc.config.ConfigConstants;
import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.SubsystemUnit;
import frc.lib.subsystems.TalonFXMotorType;
import frc.lib.subsystems.real.MultiMotorRollerSubsystem.MotorConfig;
import frc.lib.subsystems.real.ServoMotorSubsystemConfig;
import frc.lib.subsystems.real.ServoMotorSubsystemWithCanCoderConfig;
import java.util.List;
import org.wpilib.math.util.Units;

public class IntakeConstants {
  // ==================== Intake Roller ====================
  public static final int kRightRollerID = 30;
  public static final int kLeftRollerID = 33;
  private static final double kRotorToRollerGearRatio = 12.0 / 20.0;
  private static final double kRollerMomentOfInertia = 0.001;

  /** 2910 ReBlitz intake limits: autonomous bursts, then reduced teleop battery demand. */
  public static CurrentLimitsConfigs rollerCurrentLimits(boolean autonomous) {
    return new CurrentLimitsConfigs()
        .withSupplyCurrentLimitEnable(true)
        .withSupplyCurrentLimit(autonomous ? 100 : 40)
        .withSupplyCurrentLowerLimit(80)
        .withSupplyCurrentLowerTime(1.0)
        .withStatorCurrentLimitEnable(true)
        .withStatorCurrentLimit(autonomous ? 120 : 100);
  }

  /**
   * Fresh, complete configs for both controllers; right is the visualization position reference.
   */
  public static List<MotorConfig> rollerMotorConfigs() {
    return List.of(
        new MotorConfig(
            "right",
            rollerConfig(
                new CANDeviceId(kRightRollerID, ConfigConstants.ROBOT_CONFIG.s4CANBus()),
                InvertedValue.Clockwise_Positive)),
        new MotorConfig(
            "left",
            rollerConfig(
                new CANDeviceId(kLeftRollerID, ConfigConstants.ROBOT_CONFIG.s0CANBus()),
                InvertedValue.CounterClockwise_Positive)));
  }

  private static ServoMotorSubsystemConfig rollerConfig(
      CANDeviceId address, InvertedValue inversion) {
    var config = new ServoMotorSubsystemConfig();
    config.unit = SubsystemUnit.RADIANS;
    config.talonCANID = address;
    config.motorType = TalonFXMotorType.KRAKEN_X60;
    config.momentOfInertia = kRollerMomentOfInertia;
    // CTRE reports mechanism rotations after applying its 20/12 feedback reduction.
    config.unitToRotorRatio = Units.rotationsToRadians(1);
    config.fxConfig =
        new TalonFXConfiguration()
            // Both motors need full gains. Retain the existing right motor's gains pending tuning.
            .withSlot0(
                new Slot0Configs()
                    .withKP(0.435)
                    .withKI(0)
                    .withKD(0)
                    .withKG(0)
                    .withKS(0)
                    .withKV(0)
                    .withKA(0))
            .withFeedback(
                new FeedbackConfigs()
                    .withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor)
                    .withRotorToSensorRatio(1)
                    .withSensorToMechanismRatio(1 / kRotorToRollerGearRatio))
            .withTorqueCurrent(
                new TorqueCurrentConfigs()
                    .withPeakForwardTorqueCurrent(120)
                    .withPeakReverseTorqueCurrent(-120))
            // Positive output means fuel into robot. Former opposed follower becomes explicit CCW.
            // Verify both physical mounting directions and s4/s0 bus assignments on hardware.
            .withMotorOutput(
                new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Coast)
                    .withInverted(inversion))
            .withCurrentLimits(rollerCurrentLimits(true));
    return config;
  }

  // ==================== Intake Pivot ====================\\
  public static final ServoMotorSubsystemWithCanCoderConfig kIntakePivotConfig =
      new ServoMotorSubsystemWithCanCoderConfig();
  // ====CAN IDs====
  public static final int kPivotID = 31;
  public static final int kCanCoderID = 32;
  // ====Tunable Constants====
  // Position
  private static final double Tunable_Pivot_kP_Position = 70.0;
  private static final double Tunable_Pivot_kI_Position = 0.0;
  private static final double Tunable_Pivot_kD_Position = 3.0;
  private static final double Tunable_Pivot_kG_Position = 0.95;
  private static final double Tunable_Pivot_kS_Position = 0.47;
  private static final double Tunable_Pivot_kV_Position = 0.0;
  private static final double Tunable_Pivot_kA_Position = 0.0;

  // ====Motion Magic====
  private static final double Tunable_Pivot_Velo = 300;
  private static final double Tunable_Pivot_Accel = 9999; // 9999 is the maximum value for this
  private static final double Tunable_Pivot_Jerk =
      0; // 0 turns off jerk control. Jerk control evidently has issues.
  // ====MISC====
  private static final double kPivotMomentOfInertia = 0.0053;
  private static final double kPivotCurrentLimitAmps = 30;
  private static final double kPivotStatorCurrentLimitAmps = 75;
  private static final double kGravityArmPositionOffset =
      Units.radiansToRotations(-0.32); // TODO: calibrate on Sandspit
  public static final double positionSetpointTolerance = Units.degreesToRadians(5);
  private static final double Pivot_Slot1_kS = 3.0;

  public static final double kPivotToleranceRad = Units.degreesToRadians(2);

  public static final double kPivotPositionToBoxCrunch = Units.degreesToRadians(60);

  // ====LIMITS====
  public static final double kForwardLimitRad = Units.degreesToRadians(85);
  public static final double kReverseLimitRad = Units.degreesToRadians(-1);
  // ====GEAR RATIOS====
  private static final double kRotorToPivotGearRatio = (9.0 / 40.0) * (18.0 / 40.0) * (12.0 / 48.0);
  public static final double kSensorToPivotGearRatio = 1.0;
  public static final double kUnitsToPivotRatio =
      Units.rotationsToRadians(1); // CTRE stuff reports in mechanism rotations, we want radians
  // ====ENCODER====
  private static final double kPivotMagnetOffset = -0.16455078125; // TODO: calibrate on Sandspit
  //     public static final double kPivotMagnetDiscontinuityPointRotations =
  // CTREUtil.calculateCanCoderDiscontinuityPoint(
  //             kReverseLimitRad,
  //             kForwardLimitRad,
  //             (kForwardLimitRad + kReverseLimitRad) / 2.0,
  //             kSensorToPivotGearRatio,
  //             kUnitsToPivotRatio);
  // 0.611328125
  public static final double kPivotMagnetDiscontinuityPointRotations =
      0.4; // Calculated value from above function, but manually set this so that we can
  // adjust
  // the
  // precise values of kReverseLimitRad and kForwardLimitRad without changing the
  // discontinuity point

  // ====MOTOR CONFIGS====
  private static final TalonFXConfiguration pivotFXConfig =
      new TalonFXConfiguration()
          .withSlot0(
              new Slot0Configs()
                  .withKP(Tunable_Pivot_kP_Position)
                  .withKI(Tunable_Pivot_kI_Position)
                  .withKD(Tunable_Pivot_kD_Position)
                  .withKG(Tunable_Pivot_kG_Position)
                  .withKS(Tunable_Pivot_kS_Position)
                  .withKV(Tunable_Pivot_kV_Position)
                  .withKA(Tunable_Pivot_kA_Position)
                  .withGravityType(GravityTypeValue.Arm_Cosine)
                  .withGravityArmPositionOffset(kGravityArmPositionOffset))
          .withFeedback(
              new FeedbackConfigs()
                  .withFeedbackSensorSource(FeedbackSensorSourceValue.FusedCANcoder)
                  .withFeedbackRemoteSensorID(kCanCoderID)
                  .withRotorToSensorRatio(1 / (kRotorToPivotGearRatio / kSensorToPivotGearRatio))
                  .withSensorToMechanismRatio(1 / kSensorToPivotGearRatio))
          .withMotionMagic(
              new MotionMagicConfigs()
                  .withMotionMagicCruiseVelocity(Tunable_Pivot_Velo)
                  .withMotionMagicAcceleration(Tunable_Pivot_Accel)
                  .withMotionMagicJerk(Tunable_Pivot_Jerk))
          .withMotorOutput(
              new MotorOutputConfigs()
                  .withNeutralMode(NeutralModeValue.Brake)
                  .withInverted(InvertedValue.CounterClockwise_Positive))
          .withSoftwareLimitSwitch(
              new SoftwareLimitSwitchConfigs()
                  .withForwardSoftLimitEnable(true)
                  .withReverseSoftLimitEnable(true)
                  .withForwardSoftLimitThreshold(Units.radiansToRotations(kForwardLimitRad))
                  .withReverseSoftLimitThreshold(Units.radiansToRotations(kReverseLimitRad)))
          .withCurrentLimits(
              new CurrentLimitsConfigs()
                  .withSupplyCurrentLimitEnable(true)
                  .withStatorCurrentLimitEnable(true)
                  .withStatorCurrentLimit(kPivotStatorCurrentLimitAmps)
                  .withSupplyCurrentLimit(kPivotCurrentLimitAmps))
          .withSlot1(
              new Slot1Configs()
                  .withKP(0.001)
                  .withKI(0.0)
                  .withKD(0.0)
                  .withKG(Tunable_Pivot_kG_Position)
                  .withKS(Pivot_Slot1_kS)
                  .withKV(0.0)
                  .withKA(0.0)
                  .withGravityType(GravityTypeValue.Arm_Cosine)
                  .withGravityArmPositionOffset(kGravityArmPositionOffset));

  // ====CANCODER CONFIGS====
  private static final CANcoderConfiguration pivotCanCoderConfig =
      new CANcoderConfiguration()
          .withMagnetSensor(
              new MagnetSensorConfigs()
                  .withMagnetOffset(kPivotMagnetOffset)
                  .withAbsoluteSensorDiscontinuityPoint(kPivotMagnetDiscontinuityPointRotations)
                  .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive));

  static {
    // ====MOTOR=====
    kIntakePivotConfig.name = "Intake Pivot";
    kIntakePivotConfig.unit = SubsystemUnit.RADIANS;
    kIntakePivotConfig.talonCANID =
        new CANDeviceId(kPivotID, ConfigConstants.ROBOT_CONFIG.s2CANBus());
    kIntakePivotConfig.fxConfig = pivotFXConfig;
    kIntakePivotConfig.motorType = TalonFXMotorType.KRAKEN_X44_FOC;
    kIntakePivotConfig.momentOfInertia = kPivotMomentOfInertia;
    kIntakePivotConfig.unitToRotorRatio = kUnitsToPivotRatio;
    kIntakePivotConfig.cancoderToUnitsRatio = kUnitsToPivotRatio * kSensorToPivotGearRatio;

    // ====CANCODER=====
    kIntakePivotConfig.canCoderConfig.CANID =
        new CANDeviceId(kCanCoderID, ConfigConstants.ROBOT_CONFIG.s2CANBus());
    kIntakePivotConfig.canCoderConfig.config = pivotCanCoderConfig;
    kIntakePivotConfig.isFusedCancoder = true;
    kIntakePivotConfig.ratioForSim = kRotorToPivotGearRatio;
    kIntakePivotConfig.cancoderUnitsForSim = kSensorToPivotGearRatio;
  }

  public static final double kIntakeDeployedAngleRad = Units.degreesToRadians(-1); // Todo: Update

  public static final double kIntakeEjectingAngleRad = Units.degreesToRadians(-1);

  public static final double kIntakeStowedAngleRad = Units.degreesToRadians(85); // Todo: Update
  public static final double kIntakePushingAngleRad = Units.degreesToRadians(20);

  public static final double kIntakePushingCurrentAmps = 30;

  public static final double kIntakeRollerSpeedVolts = 10; // Todo: Update

  // Must stay below the 75 A stator limit so a current-limited jam is still detected.
  public static final double kIntakePivotStalledAmps = 50;
  public static final double kIntakePivotStalledVelocityRadPS = Units.degreesToRadians(15);

  public static final double kIntakeRollerStalledAmps = 100; // todo: update
  public static final double kIntakeRollerVelocityRadPS =
      0.0; // Disabled until a positive hardware threshold is tuned.

  public static final double kIntakeBackOffRadians = Units.degreesToRadians(10);
}
