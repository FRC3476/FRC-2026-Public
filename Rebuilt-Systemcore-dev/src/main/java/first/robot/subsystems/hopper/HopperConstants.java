package first.robot.subsystems.hopper;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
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

public class HopperConstants {
  // ====STATES====
  public enum HopperState {
    IDLE, FEEDING, REVERSE, JAMMED
  }

  // ==================== Hopper ====================
  public static final GenericSubsystemConfig HOPPER_CONFIG = new GenericSubsystemConfig();
  // ======Motor Configs======
  private static final GenericMotorConfig HOPPER_MOTOR_CONFIG = HOPPER_CONFIG.addMotorConfig();
  // ====GEAR RATIOS====
  private static final double ROTOR_TO_HOPPER_GEAR_RATIO = (1.0 / 5.0);
  private static final double SENSOR_TO_HOPPER_GEAR_RATIO = ROTOR_TO_HOPPER_GEAR_RATIO;
  private static final double UNITS_TO_HOPPER_RATIO = Units.rotationsToRadians(1); // CTRE stuff reports in mechanism
  // rotations, we want radians
  // ====OTHER====
  public static final double HOPPER_REVERSE_TIME_SECONDS = 0.2;

  // ====MOTOR CONFIGS====
  public static final TalonFXConfiguration hopperFXConfig = new TalonFXConfiguration()
      .withSlot0(new Slot0Configs().withKP(2.0).withKI(0.0).withKD(0.1)
          .withKG(0.04).withKS(0.2).withKV(0.0).withKA(0.0))
      .withFeedback(new FeedbackConfigs().withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor)
          .withRotorToSensorRatio(1 / (ROTOR_TO_HOPPER_GEAR_RATIO / SENSOR_TO_HOPPER_GEAR_RATIO))
          .withSensorToMechanismRatio(1 / SENSOR_TO_HOPPER_GEAR_RATIO))
      .withMotionMagic(new MotionMagicConfigs().withMotionMagicCruiseVelocity(300)
          .withMotionMagicAcceleration(9999).withMotionMagicJerk(0))
      .withMotorOutput(new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Brake)
          .withInverted(InvertedValue.Clockwise_Positive))
      .withCurrentLimits(new CurrentLimitsConfigs().withStatorCurrentLimitEnable(true)
          .withStatorCurrentLimit(70).withSupplyCurrentLimitEnable(true)
          .withSupplyCurrentLimit(40));

  static {
    // ====MOTOR=====
    HOPPER_CONFIG.name = "Hopper";
    HOPPER_CONFIG.unit = SubsystemUnit.RADIANS;
    HOPPER_CONFIG.momentOfInertia = 0.0001;
    HOPPER_CONFIG.unitToRotorRatio = UNITS_TO_HOPPER_RATIO;

    HOPPER_MOTOR_CONFIG.talonCANID = new CANDeviceId(51, ConfigConstants.ROBOT_CONFIG.s1CANBus());
    HOPPER_MOTOR_CONFIG.fxConfig = hopperFXConfig;
    HOPPER_MOTOR_CONFIG.motorType = TalonFXMotorType.KRAKEN_X60_FOC;
  }
}
