package first.robot.subsystems.box;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import first.config.ConfigConstants;
import first.lib.subsystems.config.GenericSubsystemConfig;
import first.lib.subsystems.config.GenericSubsystemConfig.GenericMotorConfig;
import first.lib.subsystems.util.CANDeviceId;
import first.lib.subsystems.util.SubsystemUnit;
import first.lib.subsystems.util.TalonFXMotorType;

import org.wpilib.math.util.Units;

public class BoxConstants {
  // ====STATES====
  public static enum BoxState {
    STOWED, PUSHING_STOW, EXTEND, CLIMB, NONE
  }

  // ==================== Climber Elevator ====================
  public static final GenericSubsystemConfig BOX_CONFIG = new GenericSubsystemConfig();
  // ======Motor Configs======
  private static final GenericMotorConfig BOX_MOTOR_CONFIG = BOX_CONFIG.addMotorConfig();
  // ====GEAR RATIOS====
  private static final double ROTOR_TO_MECHANISM_RATIO = (9.0 / 48.0) * (18.0 / 48.0) * (18.0 / 62.0);
  private static final double SENSOR_TO_MECHANISM_RATIO = ROTOR_TO_MECHANISM_RATIO;
  private static final double DRUM_RADIUS_METERS = Units.inchesToMeters(1.757) / 2.0;
  private static final double MOTOR_ROTATIONS_TO_MECHANISM_RATIO = Units.rotationsToRadians(1) * (DRUM_RADIUS_METERS);
  // ====LIMITS====
  private static final double UP_LIMIT = Units.inchesToMeters(8.4);
  private static final double DOWN_LIMIT = 0.0;
  // ====STATE POSITIONS====
  public static final double EXTENSION_POSITION_METERS = UP_LIMIT;
  public static final double STOW_POSITION_METERS = DOWN_LIMIT;
  public static final double CLIMBED_POSITION_METERS = Units.inchesToMeters(2.75);
  public static final double POSITION_TOLERANCE_METERS = Units.inchesToMeters(1);
  // ====STALL PARAMETERS====
  public static final double STALLED_AMPS = 90;
  public static final double STALLED_VELOCITY_RADPS = 0.1;
  // ====MISC====
  public static final double ZERO_DEADLINE_SECONDS = 3;
  public static final double ZERO_POSITION_METERS = Units.inchesToMeters(-0.1);
  public static final double STALLED_DEBOUNCE_SECONDS = 0.3;
  // ====MOTOR CONFIGS====
  private static final TalonFXConfiguration FX_CONFIG = new TalonFXConfiguration()
      .withSlot0(new Slot0Configs().withKP(50).withKI(0).withKD(0)
          .withKG(0).withKS(0).withKV(0).withKA(0)
          .withGravityType(GravityTypeValue.Elevator_Static))
      .withFeedback(new FeedbackConfigs().withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor)
          .withRotorToSensorRatio(1 / (ROTOR_TO_MECHANISM_RATIO / SENSOR_TO_MECHANISM_RATIO))
          .withSensorToMechanismRatio(1 / (SENSOR_TO_MECHANISM_RATIO)))
      .withSoftwareLimitSwitch(new SoftwareLimitSwitchConfigs().withForwardSoftLimitEnable(true)
          .withReverseSoftLimitEnable(true)
          .withForwardSoftLimitThreshold(Math.max(((UP_LIMIT) / MOTOR_ROTATIONS_TO_MECHANISM_RATIO), ((DOWN_LIMIT)
              / MOTOR_ROTATIONS_TO_MECHANISM_RATIO)))
          .withReverseSoftLimitThreshold(Math.min(((UP_LIMIT) / MOTOR_ROTATIONS_TO_MECHANISM_RATIO), ((DOWN_LIMIT)
              / MOTOR_ROTATIONS_TO_MECHANISM_RATIO))))
      .withMotionMagic(new MotionMagicConfigs().withMotionMagicCruiseVelocity(300)
          .withMotionMagicAcceleration(3000).withMotionMagicJerk(10000))
      .withMotorOutput(new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Brake)
          .withInverted(InvertedValue.Clockwise_Positive))
      .withCurrentLimits(
          new CurrentLimitsConfigs().withSupplyCurrentLimitEnable(true).withSupplyCurrentLimit(80));
  // ====FILL CONFIGS====
  static {
    BOX_CONFIG.name = "Box";
    BOX_CONFIG.unit = SubsystemUnit.METERS;
    BOX_CONFIG.momentOfInertia = 0.0001;
    BOX_CONFIG.unitToRotorRatio = MOTOR_ROTATIONS_TO_MECHANISM_RATIO;

    BOX_MOTOR_CONFIG.talonCANID = new CANDeviceId(61, ConfigConstants.ROBOT_CONFIG.s1CANBus());
    BOX_MOTOR_CONFIG.fxConfig = FX_CONFIG;
    BOX_MOTOR_CONFIG.motorType = TalonFXMotorType.KRAKEN_X60_FOC;
  }
}
