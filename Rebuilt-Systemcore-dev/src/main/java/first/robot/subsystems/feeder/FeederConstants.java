package first.robot.subsystems.feeder;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import first.config.ConfigConstants;
import first.lib.subsystems.config.GenericSubsystemConfig;
import first.lib.subsystems.config.GenericSubsystemConfig.FollowMode;
import first.lib.subsystems.config.GenericSubsystemConfig.GenericMotorConfig;
import first.lib.subsystems.util.CANDeviceId;
import first.lib.subsystems.util.SubsystemUnit;
import first.lib.subsystems.util.TalonFXMotorType;
import first.lib.util.CTREUtil;

import org.wpilib.math.util.Units;

public class FeederConstants {
  // ====STATES====
  public static enum FeederState {
    IDLE, FEEDING, REVERSE
  }

  // ==================== Feeder ====================
  public static final GenericSubsystemConfig FEEDER_CONFIG = new GenericSubsystemConfig();
  // ======Motor Configs======
  private static final GenericMotorConfig FEEDER_LEADER_CONFIG = FEEDER_CONFIG.addLeadMotorConfig();
  private static final GenericMotorConfig FEEDER_FOLLOWER_CONFIG = FEEDER_CONFIG.addMotorConfig();
  // ====GEAR RATIOS====
  private static final double ROTOR_TO_FEEDER_GEAR_RATIO = 1.0 / 2.0;
  private static final double SENSOR_TO_FEEDER_GEAR_RATIO = ROTOR_TO_FEEDER_GEAR_RATIO;
  private static final double UNITS_TO_FEEDER_RATIO = Units.rotationsToRadians(1);
  // ====Misc====
  private static final double SPEED_SCALE = 2.0 / 3.0;
  public static final double FEED_RPM = 2750 * SPEED_SCALE;
  public static final double FEEDER_UPDATE_SIGNAL_HERTZ = 250;
  public static final double VELOCITY_TOLERANCE_RADPS = 20;
  public static final double REVERSE_TIME_SECONDS = 0.25;

  // ====MOTOR CONFIGS====
  private static final TalonFXConfiguration feederLeaderFXConfig = new TalonFXConfiguration()
      .withSlot0(new Slot0Configs().withKP(0.15188).withKI(0.0).withKD(0.0)
          .withKG(0.0).withKS(0.52578).withKV(0.201652).withKA(0.0))
      .withFeedback(new FeedbackConfigs().withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor)
          .withRotorToSensorRatio(1 / (ROTOR_TO_FEEDER_GEAR_RATIO / SENSOR_TO_FEEDER_GEAR_RATIO))
          .withSensorToMechanismRatio(1 / SENSOR_TO_FEEDER_GEAR_RATIO))
      .withMotionMagic(new MotionMagicConfigs().withMotionMagicCruiseVelocity(300)
          .withMotionMagicAcceleration(9999).withMotionMagicJerk(0))
      .withMotorOutput(new MotorOutputConfigs().withInverted(InvertedValue.CounterClockwise_Positive)
          .withNeutralMode(NeutralModeValue.Coast))
      .withVoltage(new VoltageConfigs().withPeakForwardVoltage(12).withPeakReverseVoltage(-12))
      .withCurrentLimits(new CurrentLimitsConfigs().withStatorCurrentLimitEnable(true)
          .withStatorCurrentLimit(80).withSupplyCurrentLimitEnable(true)
          .withSupplyCurrentLimit(40));

  static {
    FEEDER_CONFIG.name = "Feeder";
    FEEDER_CONFIG.unit = SubsystemUnit.RADIANS;
    FEEDER_CONFIG.momentOfInertia = 0.00001;
    FEEDER_CONFIG.unitToRotorRatio = UNITS_TO_FEEDER_RATIO;
    FEEDER_CONFIG.followMode = FollowMode.FOLLOW;

    FEEDER_LEADER_CONFIG.name = "Leader";
    FEEDER_LEADER_CONFIG.talonCANID = new CANDeviceId(41, ConfigConstants.ROBOT_CONFIG.s1CANBus());
    FEEDER_LEADER_CONFIG.fxConfig = feederLeaderFXConfig;
    FEEDER_LEADER_CONFIG.motorType = TalonFXMotorType.KRAKEN_X44_FOC;
    FEEDER_LEADER_CONFIG.kSignalUpdateHertz = FEEDER_UPDATE_SIGNAL_HERTZ;

    FEEDER_FOLLOWER_CONFIG.name = "Follower";
    FEEDER_FOLLOWER_CONFIG.talonCANID = new CANDeviceId(47, ConfigConstants.ROBOT_CONFIG.s1CANBus());
    FEEDER_FOLLOWER_CONFIG.fxConfig = CTREUtil.invertedClone(feederLeaderFXConfig);;
    FEEDER_FOLLOWER_CONFIG.motorType = TalonFXMotorType.KRAKEN_X44_FOC;
  }
}
