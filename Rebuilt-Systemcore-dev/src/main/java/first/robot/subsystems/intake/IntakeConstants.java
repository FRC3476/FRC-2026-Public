package first.robot.subsystems.intake;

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

import first.config.ConfigConstants;
import first.lib.subsystems.config.GenericSubsystemConfig;
import first.lib.subsystems.config.GenericSubsystemWithCanCoderConfig;
import first.lib.subsystems.config.GenericSubsystemConfig.FollowMode;
import first.lib.subsystems.config.GenericSubsystemConfig.GenericMotorConfig;
import first.lib.subsystems.util.CANDeviceId;
import first.lib.subsystems.util.SubsystemUnit;
import first.lib.subsystems.util.TalonFXMotorType;
import first.lib.util.CTREUtil;

import org.wpilib.math.util.Units;

public class IntakeConstants {

  public enum IntakeState {
    IDLE, STOWED, INTAKING, EJECTING, PUSHING_DOWN, AGITATING, PUSHING_UP, DOWNSTOPPED
  }

  // ==================== Intake Roller ====================
  public static final GenericSubsystemConfig INTAKE_ROLLER_CONFIG = new GenericSubsystemConfig();
  // ======Motor Configs======
  private static final GenericMotorConfig INTAKE_RIGHT_ROLLER_CONFIG = INTAKE_ROLLER_CONFIG.addMotorConfig();
  private static final GenericMotorConfig INTAKE_LEFT_ROLLER_CONFIG = INTAKE_ROLLER_CONFIG.addMotorConfig();
  // ====CURRENT_LIMITS====
  public static final double ROLLER_CURRENT_LIMIT_AMPS = 40;
  public static final double AUTO_ROLLER_CURRENT_LIMIT_AMPS = 100;
  // ====GEAR RATIOS====
  private static final double ROTOR_TO_ROLLER_GEAR_RATIO = (12.0 / 20.0);
  private static final double SENSOR_TO_ROLLER_GEAR_RATIO = ROTOR_TO_ROLLER_GEAR_RATIO;
  private static final double UNITS_TO_ROLLER_RATIO = Units.rotationsToRadians(1); // CTRE stuff reports in mechanism
  // rotations, we want radians

  // ====MOTOR CONFIGS====
  private static final TalonFXConfiguration rollerRightFXConfig = new TalonFXConfiguration()
      .withSlot0(new Slot0Configs().withKP(0.435).withKI(0).withKD(0)
          .withKG(0).withKS(0).withKV(0).withKA(0))
      .withFeedback(new FeedbackConfigs().withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor)
          .withRotorToSensorRatio(1 / (ROTOR_TO_ROLLER_GEAR_RATIO / SENSOR_TO_ROLLER_GEAR_RATIO))
          .withSensorToMechanismRatio(1 / SENSOR_TO_ROLLER_GEAR_RATIO))
      .withMotionMagic(new MotionMagicConfigs().withMotionMagicCruiseVelocity(300)
          .withMotionMagicAcceleration(9999).withMotionMagicJerk(0))
      .withTorqueCurrent(
          new TorqueCurrentConfigs().withPeakForwardTorqueCurrent(120).withPeakReverseTorqueCurrent(-120))
      .withMotorOutput(new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Coast)
          .withInverted(InvertedValue.Clockwise_Positive))
      .withCurrentLimits(new CurrentLimitsConfigs().withSupplyCurrentLimitEnable(true)
          .withSupplyCurrentLimit(ROLLER_CURRENT_LIMIT_AMPS));

  static {
    INTAKE_ROLLER_CONFIG.name = "Intake Roller";
    INTAKE_ROLLER_CONFIG.unit = SubsystemUnit.RADIANS;
    INTAKE_ROLLER_CONFIG.unitToRotorRatio = UNITS_TO_ROLLER_RATIO;
    INTAKE_ROLLER_CONFIG.momentOfInertia = 0.00001;
    INTAKE_ROLLER_CONFIG.followMode = FollowMode.MULTI_BUS;

    INTAKE_RIGHT_ROLLER_CONFIG.name = "Intake Right Roller";
    INTAKE_RIGHT_ROLLER_CONFIG.talonCANID = new CANDeviceId(30, ConfigConstants.ROBOT_CONFIG.s3CANBus());
    INTAKE_RIGHT_ROLLER_CONFIG.fxConfig = rollerRightFXConfig;
    INTAKE_RIGHT_ROLLER_CONFIG.motorType = TalonFXMotorType.KRAKEN_X60;

    INTAKE_LEFT_ROLLER_CONFIG.name = "Intake Left Roller";
    INTAKE_LEFT_ROLLER_CONFIG.talonCANID = new CANDeviceId(33, ConfigConstants.ROBOT_CONFIG.s3CANBus());
    INTAKE_LEFT_ROLLER_CONFIG.fxConfig = CTREUtil.invertedClone(rollerRightFXConfig);;
    INTAKE_LEFT_ROLLER_CONFIG.motorType = TalonFXMotorType.KRAKEN_X60;
  }

  // ==================== Intake Pivot ====================
  public static final GenericSubsystemWithCanCoderConfig INTAKE_PIVOT_CONFIG = new GenericSubsystemWithCanCoderConfig();
  // ======Motor Configs======
  private static final GenericMotorConfig INTAKE_PIVOT_MOTOR_CONFIG = INTAKE_PIVOT_CONFIG.addMotorConfig();
  // ====SHARED MOTOR CONFIG VALUES====
  private static final double kG = 0.95;
  private static final double GRAVITY_ARM_POSITION_OFFSET = Units.radiansToRotations(-0.32);
  // ====GEAR RATIOS====
  private static final double ROTOR_TO_PIVOT_GEAR_RATIO = (9.0 / 40.0) * (18.0 / 40.0) * (12.0 / 48.0);
  public static final double SENSOR_TO_PIVOT_GEAR_RATIO = 1.0;
  public static final double UNITS_TO_PIVOT_RATIO = Units.rotationsToRadians(1); // CTRE stuff reports in mechanism
  // rotations, we want radians
  // ====LIMITS====
  public static final double FORWARD_LIMIT_RAD = Units.degreesToRadians(85);
  public static final double REVERSE_LIMIT_RAD = Units.degreesToRadians(-1);
  // ====STATE POSITIONS====
  public static final double DEPLOYED_ANGLE_RAD = Units.degreesToRadians(-1);
  public static final double EJECTING_ANGLE_RAD = Units.degreesToRadians(-1);
  public static final double STOWED_ANGLE_RAD = Units.degreesToRadians(85);
  public static final double PUSHING_ANGLE_RAD = Units.degreesToRadians(20);
  public static final double BACK_OFF_RADIANS = Units.degreesToRadians(10);
  public static final double POSITION_TOLERANCE_RAD = Units.degreesToRadians(5);
  // ====STALL PARAMETERS====
  public static final double INTAKE_PIVOT_STALLED_AMPS = 50;
  public static final double INTAKE_PIVOT_STALLED_VELOCITY_RAD_PS = Units.degreesToRadians(15);
  // ====ENCODER====
  private static final int CAN_CODER_ID = 32;
  private static final double PIVOT_MAGNET_OFFSET = -0.16455078125;
  // public static final double PIVOT_MAGNET_DISCONTINUITY_POINT_ROTATIONS =
  // CTREUtil.calculateCanCoderDiscontinuityPoint(REVERSE_LIMIT_RAD,FORWARD_LIMIT_RAD,
  // (FORWARD_LIMIT_RAD + REVERSE_LIMIT_RAD) / 2.0,
  // SENSOR_TO_PIVOT_GEAR_RATIO,UNITS_TO_PIVOT_RATIO);
  // = 0.611328125
  // Calculated value from above function, but manually set this so that we can
  // adjust the precise values of REVERSE_LIMIT_RAD and FORWARD_LIMIT_RAD without changing the discontinuity point
  public static final double PIVOT_MAGNET_DISCONTINUITY_POINT_ROTATIONS = 0.4;

  // ====MOTOR CONFIGS====
  private static final TalonFXConfiguration pivotFXConfig = new TalonFXConfiguration()
      .withSlot0(new Slot0Configs().withKP(70.0).withKI(0.0)
          .withKD(3.0).withKG(kG).withKS(0.47)
          .withKV(0.0).withKA(0.0)
          .withGravityType(GravityTypeValue.Arm_Cosine).withGravityArmPositionOffset(GRAVITY_ARM_POSITION_OFFSET))
      .withSlot1(new Slot1Configs().withKP(0.001).withKI(0.0).withKD(0.0).withKG(kG)
          .withKS(3.0).withKV(0.0).withKA(0.0).withGravityType(GravityTypeValue.Arm_Cosine)
          .withGravityArmPositionOffset(GRAVITY_ARM_POSITION_OFFSET))
      .withFeedback(new FeedbackConfigs().withFeedbackSensorSource(FeedbackSensorSourceValue.FusedCANcoder)
          .withFeedbackRemoteSensorID(CAN_CODER_ID)
          .withRotorToSensorRatio(1 / (ROTOR_TO_PIVOT_GEAR_RATIO / SENSOR_TO_PIVOT_GEAR_RATIO))
          .withSensorToMechanismRatio(1 / SENSOR_TO_PIVOT_GEAR_RATIO))
      .withMotionMagic(new MotionMagicConfigs().withMotionMagicCruiseVelocity(300)
          .withMotionMagicAcceleration(9999).withMotionMagicJerk(0))
      .withMotorOutput(new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Brake)
          .withInverted(InvertedValue.CounterClockwise_Positive))
      .withSoftwareLimitSwitch(new SoftwareLimitSwitchConfigs().withForwardSoftLimitEnable(true)
          .withReverseSoftLimitEnable(true).withForwardSoftLimitThreshold(Units.radiansToRotations(FORWARD_LIMIT_RAD))
          .withReverseSoftLimitThreshold(Units.radiansToRotations(REVERSE_LIMIT_RAD)))
      .withCurrentLimits(new CurrentLimitsConfigs().withSupplyCurrentLimitEnable(true).withStatorCurrentLimitEnable(
          true)
          .withStatorCurrentLimit(75).withSupplyCurrentLimit(30));

  // ====CANCODER CONFIGS====
  private static final CANcoderConfiguration pivotCanCoderConfig = new CANcoderConfiguration()
      .withMagnetSensor(new MagnetSensorConfigs().withMagnetOffset(PIVOT_MAGNET_OFFSET)
          .withAbsoluteSensorDiscontinuityPoint(PIVOT_MAGNET_DISCONTINUITY_POINT_ROTATIONS)
          .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive));

  static {
    INTAKE_PIVOT_CONFIG.name = "Intake Pivot";
    INTAKE_PIVOT_CONFIG.unit = SubsystemUnit.RADIANS;
    INTAKE_PIVOT_CONFIG.momentOfInertia = 0.0053;
    INTAKE_PIVOT_CONFIG.unitToRotorRatio = UNITS_TO_PIVOT_RATIO;
    INTAKE_PIVOT_CONFIG.cancoderToUnitsRatio = UNITS_TO_PIVOT_RATIO * SENSOR_TO_PIVOT_GEAR_RATIO;

    INTAKE_PIVOT_MOTOR_CONFIG.talonCANID = new CANDeviceId(31, ConfigConstants.ROBOT_CONFIG.s1CANBus());
    INTAKE_PIVOT_MOTOR_CONFIG.fxConfig = pivotFXConfig;
    INTAKE_PIVOT_MOTOR_CONFIG.motorType = TalonFXMotorType.KRAKEN_X44_FOC;

    // ====CANCODER=====
    INTAKE_PIVOT_CONFIG.canCoderConfig.CANID = new CANDeviceId(CAN_CODER_ID, ConfigConstants.ROBOT_CONFIG.s1CANBus());
    INTAKE_PIVOT_CONFIG.canCoderConfig.config = pivotCanCoderConfig;
    INTAKE_PIVOT_CONFIG.ratioForSim = ROTOR_TO_PIVOT_GEAR_RATIO;
    INTAKE_PIVOT_CONFIG.cancoderUnitsForSim = SENSOR_TO_PIVOT_GEAR_RATIO;
  }

}
