package first.robot.subsystems.shooter;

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

import first.config.ConfigConstants;
import first.lib.subsystems.config.GenericSubsystemConfig;
import first.lib.subsystems.config.GenericSubsystemConfig.GenericMotorConfig;
import first.lib.subsystems.util.CANDeviceId;
import first.lib.subsystems.util.SubsystemUnit;
import first.lib.subsystems.util.TalonFXMotorType;

import org.wpilib.math.util.Units;

public class HoodConstants {
  // ==================== Hood ====================
  public static final GenericSubsystemConfig HOOD_CONFIG = new GenericSubsystemConfig();
  // ======Motor Configs======
  private static final GenericMotorConfig HOOD_MOTOR_CONFIG = HOOD_CONFIG.addMotorConfig();
  // ====GEAR RATIOS====
  private static final double ROTOR_TO_HOOD_GEAR_RATIO = (9.0 / 40.0) * (18.0 / 40.0) * (10.0 / 160.0);
  private static final double SENSOR_TO_HOOD_GEAR_RATIO = ROTOR_TO_HOOD_GEAR_RATIO;
  private static final double UNITS_TO_HOOD_RATIO = Units.rotationsToRadians(1); // CTRE stuff reports in mechanism
  // rotations, we want radians
  private static final double UNIT_TO_ROTOR_OFFSET_UNITS = Units.degreesToRadians(80);
  // ====LIMITS====
  public static final double FORWARD_LIMIT_RADS = Units.degreesToRadians(35);
  public static final double REVERSE_LIMIT_RADS = Units.degreesToRadians(80);
  // ====STATE POSITIONS====
  public static final double STOWED_ANGLE_RADIANS = Units.degreesToRadians(78);
  public static final double TOLERANCE_RADIANS = Units.degreesToRadians(1);
  // ====STALL PARAMETERS====
  public static final double STALLED_VELOCITY_RADPS = 0.01;
  public static final double STALLED_AMPS = 10;
  // ====MISC====
  public static final double ZEROING_VOLTS = 4.0;
  public static final double ZERO_STARTUP_SECONDS = 0.2;
  public static final double ZERO_DEADLINE_SECONDS = 30;
  public static final double STALLED_DEBOUNCE_SECONDS = 0.1;
  // ====SENSORS====
  public static final int SENSOR_SMART_IO_CHANNEL = 0;

  // ====MOTOR CONFIGS====
  private static final TalonFXConfiguration hoodFXConfig = new TalonFXConfiguration()
      .withSlot0(new Slot0Configs().withKP(500.0).withKI(0.0).withKD(20.0)
          .withKG(0.0).withKS(0.51).withKV(0.0).withKA(0.0))
      .withFeedback(new FeedbackConfigs().withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor)
          .withRotorToSensorRatio(1 / (ROTOR_TO_HOOD_GEAR_RATIO / SENSOR_TO_HOOD_GEAR_RATIO))
          .withSensorToMechanismRatio(1 / SENSOR_TO_HOOD_GEAR_RATIO))
      .withMotionMagic(new MotionMagicConfigs().withMotionMagicCruiseVelocity(300)
          .withMotionMagicAcceleration(9999).withMotionMagicJerk(0))
      .withMotorOutput(new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Brake)
          .withInverted(InvertedValue.CounterClockwise_Positive))
      .withSoftwareLimitSwitch(new SoftwareLimitSwitchConfigs().withForwardSoftLimitEnable(true)
          .withReverseSoftLimitEnable(true)
          .withForwardSoftLimitThreshold(Math.max(((FORWARD_LIMIT_RADS - UNIT_TO_ROTOR_OFFSET_UNITS)
              / UNITS_TO_HOOD_RATIO),
              ((REVERSE_LIMIT_RADS - UNIT_TO_ROTOR_OFFSET_UNITS) / UNITS_TO_HOOD_RATIO)))
          .withReverseSoftLimitThreshold(Math.min(((FORWARD_LIMIT_RADS - UNIT_TO_ROTOR_OFFSET_UNITS)
              / UNITS_TO_HOOD_RATIO),
              ((REVERSE_LIMIT_RADS - UNIT_TO_ROTOR_OFFSET_UNITS) / UNITS_TO_HOOD_RATIO))))
      .withCurrentLimits(new CurrentLimitsConfigs().withStatorCurrentLimitEnable(true)
          .withStatorCurrentLimit(60).withSupplyCurrentLimitEnable(true)
          .withSupplyCurrentLimit(20));

  static {
    // ====MOTOR=====
    HOOD_CONFIG.name = "Hood";
    HOOD_CONFIG.unit = SubsystemUnit.RADIANS;
    HOOD_CONFIG.momentOfInertia = 0.00001;
    HOOD_CONFIG.unitToRotorRatio = UNITS_TO_HOOD_RATIO;
    HOOD_CONFIG.unitToRotorOffsetUnits = UNIT_TO_ROTOR_OFFSET_UNITS;

    HOOD_MOTOR_CONFIG.talonCANID = new CANDeviceId(43, ConfigConstants.ROBOT_CONFIG.s0CANBus());
    HOOD_MOTOR_CONFIG.fxConfig = hoodFXConfig;
    HOOD_MOTOR_CONFIG.motorType = TalonFXMotorType.KRAKEN_X44_FOC;
  }
}
