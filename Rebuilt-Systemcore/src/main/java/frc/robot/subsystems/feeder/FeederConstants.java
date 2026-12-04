package frc.robot.subsystems.feeder;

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
import frc.config.ConfigConstants;
import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.SubsystemUnit;
import frc.lib.subsystems.TalonFXMotorType;
import frc.lib.subsystems.real.FlywheelSubsystemConfig;
import frc.lib.subsystems.real.ServoMotorSubsystemWithFollowersConfig;
import org.wpilib.math.util.Units;

public class FeederConstants {
  // ======Master Config====
  public static final FlywheelSubsystemConfig kFeederConfig = new FlywheelSubsystemConfig();
  // ======Follower Configs=======
  public static final FlywheelSubsystemConfig.FlywheelFollowerConfig kFeederFollowerConfig =
      new FlywheelSubsystemConfig.FlywheelFollowerConfig();

  // ====CAN IDs====
  public static final int kFeederID = 41; // Right Feeder
  public static final int kFeederFollowerID = 47; // Left feeder

  // FOC voltage gains for the 1:2 reduction, in roller rev/s. kS and kV replace the
  // 2026-10-04 1:1 identification. Loaded recovery and reverse operation remain outside
  // this tuning validation.
  public static final boolean VOLTAGE_GAINS_VALIDATED = true;
  public static final double SPEED_SCALE = 2.0 / 3.0;
  public static final double FEED_RPM = 2750 * SPEED_SCALE;
  // ====Tunable Constants====
  private static final double Tunable_Feeder_kP = 0.15188;
  private static final double Tunable_Feeder_kI = 0.0;
  private static final double Tunable_Feeder_kD = 0.0;
  private static final double Tunable_Feeder_kG = 0.0;
  private static final double Tunable_Feeder_kS = 0.52578;
  private static final double Tunable_Feeder_kV = 0.201652;
  private static final double Tunable_Feeder_kA = 0.0;
  // ====Motion Magic====
  private static final double Tunable_Feeder_Velo = 300;
  private static final double Tunable_Feeder_Accel = 9999;
  private static final double Tunable_Feeder_Jerk = 0;
  // ====Misc====
  public static final double kFeederMomentOfInertia = 0.00001;
  public static final double kFeederCurrentLimitAmps = 40;
  public static final double kFeederStatorCurrentLimitAmps = 80;
  // Keep status traffic within the native CAN bus budget while meeting tuning's 200 Hz minimum.
  public static final double kFeederUpdateSignalHertz = 250;
  // ====GEAR RATIOS====
  // Roller rotations per rotor rotation. 1:2 is a reduction: the roller is slower than the rotor,
  // and Phoenix SensorToMechanismRatio is 2 rotor rotations per roller rotation.
  // Feed RPM remains roller speed. At 1,833.33 RPM the rotors target 3,666.67 RPM.
  private static final double kRotorToFeederGearRatio = 1.0 / 2.0;
  private static final double kSensorToFeederGearRatio = kRotorToFeederGearRatio;
  private static final double kUnitsToFeederRatio = Units.rotationsToRadians(1);
  // ====OTHER====
  public static final double velocitySetpointTolerance = 20;
  public static final double feederRevTime = 0.25;
  public static final double revTime = 0.2;
  public static final InvertedValue DIRECTION = InvertedValue.CounterClockwise_Positive;

  // ===State===
  public static enum FeederState {
    IDLE,
    FEEDING,
    REVERSE
  }

  // ====MOTOR CONFIGS====
  private static final TalonFXConfiguration feederFXConfig =
      new TalonFXConfiguration()
          .withSlot0(
              new Slot0Configs()
                  .withKP(Tunable_Feeder_kP)
                  .withKI(Tunable_Feeder_kI)
                  .withKD(Tunable_Feeder_kD)
                  .withKG(Tunable_Feeder_kG)
                  .withKS(Tunable_Feeder_kS)
                  .withKV(Tunable_Feeder_kV)
                  .withKA(Tunable_Feeder_kA))
          .withFeedback(
              new FeedbackConfigs()
                  .withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor)
                  .withRotorToSensorRatio(1 / (kRotorToFeederGearRatio / kSensorToFeederGearRatio))
                  .withSensorToMechanismRatio(1 / kSensorToFeederGearRatio))
          .withMotionMagic(
              new MotionMagicConfigs()
                  .withMotionMagicCruiseVelocity(Tunable_Feeder_Velo)
                  .withMotionMagicAcceleration(Tunable_Feeder_Accel)
                  .withMotionMagicJerk(Tunable_Feeder_Jerk))
          .withMotorOutput(
              new MotorOutputConfigs()
                  .withInverted(DIRECTION)
                  .withNeutralMode(NeutralModeValue.Coast))
          .withVoltage(new VoltageConfigs().withPeakForwardVoltage(12).withPeakReverseVoltage(-12))
          .withCurrentLimits(
              new CurrentLimitsConfigs()
                  .withStatorCurrentLimitEnable(true)
                  .withStatorCurrentLimit(kFeederStatorCurrentLimitAmps)
                  .withSupplyCurrentLimitEnable(true)
                  .withSupplyCurrentLimit(kFeederCurrentLimitAmps));

  static {
    kFeederConfig.name = "Feeder";
    kFeederConfig.gainTuningNamespace = "VoltageFOCGains";
    kFeederConfig.voltageFOCEnabled = true;
    kFeederConfig.unit = SubsystemUnit.RADIANS;
    kFeederConfig.talonCANID =
        new CANDeviceId(kFeederID, ConfigConstants.ROBOT_CONFIG.s2CANBus()); // might be swapped
    kFeederConfig.fxConfig = feederFXConfig;
    kFeederConfig.motorType = TalonFXMotorType.KRAKEN_X44_FOC;
    kFeederConfig.momentOfInertia = kFeederMomentOfInertia;
    kFeederConfig.unitToRotorRatio = kUnitsToFeederRatio;
    kFeederConfig.kSignalUpdateHertz = kFeederUpdateSignalHertz;
    kFeederConfig.velocitySetpointTolerance = velocitySetpointTolerance;

    kFeederConfig.followers =
        new ServoMotorSubsystemWithFollowersConfig.FollowerConfig[] {kFeederFollowerConfig};
  }

  static {
    // Left feeder follows the right feeder on S2.
    kFeederFollowerConfig.name = "FeederFollower";
    kFeederFollowerConfig.talonCANID =
        new CANDeviceId(kFeederFollowerID, ConfigConstants.ROBOT_CONFIG.s2CANBus());
    kFeederFollowerConfig.motorType = TalonFXMotorType.KRAKEN_X44_FOC;
    kFeederFollowerConfig.momentOfInertia = kFeederMomentOfInertia;
    kFeederFollowerConfig.unitToRotorRatio = kUnitsToFeederRatio;

    kFeederFollowerConfig.inverted = true;

    // Match opposed following of the CCW-positive leader even when neutral. Switching between
    // opposite rotor polarities flips the reported position and can create a false speed spike.
    kFeederFollowerConfig.fxConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    kFeederFollowerConfig.fxConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    kFeederFollowerConfig.fxConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    kFeederFollowerConfig.fxConfig.CurrentLimits.StatorCurrentLimit = kFeederStatorCurrentLimitAmps;
    kFeederFollowerConfig.fxConfig.Voltage.PeakForwardVoltage = 12;
    kFeederFollowerConfig.fxConfig.Voltage.PeakReverseVoltage = -12;
    kFeederFollowerConfig.fxConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    kFeederFollowerConfig.fxConfig.CurrentLimits.SupplyCurrentLimit = kFeederCurrentLimitAmps;
    kFeederFollowerConfig.fxConfig.Feedback.SensorToMechanismRatio = 1 / kSensorToFeederGearRatio;
  }
}
