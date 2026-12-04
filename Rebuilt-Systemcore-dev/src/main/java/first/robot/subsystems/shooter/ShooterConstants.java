package first.robot.subsystems.shooter;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TorqueCurrentConfigs;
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
import first.lib.util.CTREUtil;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.Units;

public class ShooterConstants {

  public enum ShooterState {
    IDLE, FIRING, PASSING
  }

  public enum ShooterOverride {
    NONE, HUB, TOWER, TRENCH, PIT, CORNER, TUNING
  }

  // ==================== Shooter ====================
  public static final GenericSubsystemConfig SHOOTER_CONFIG = new GenericSubsystemConfig();
  // ======Motor Configs======
  private static final GenericMotorConfig SHOOTER_LEADER_CONFIG = SHOOTER_CONFIG.addLeadMotorConfig();
  private static final GenericMotorConfig SHOOTER_FOLLOWER_CONFIG = SHOOTER_CONFIG.addMotorConfig();
  private static final GenericMotorConfig SHOOTER_FOLLOWER2_CONFIG = SHOOTER_CONFIG.addMotorConfig();
  private static final GenericMotorConfig SHOOTER_FOLLOWER3_CONFIG = SHOOTER_CONFIG.addMotorConfig();
  // ====GEAR RATIOS====
  private static final double ROTOR_TO_SHOOTER_GEAR_RATIO = 1.0;
  private static final double SENSOR_TO_SHOOTER_GEAR_RATIO = ROTOR_TO_SHOOTER_GEAR_RATIO;
  private static final double UNITS_TO_SHOOTER_RATIO = Units.rotationsToRadians(1); // CTRE stuff reports in mechanism
  // rotations, we want radians
  // ====Misc====
  // Should be higher, but systemcore canbus isn't CanFD
  private static final double SHOOTER_UPDATE_SIGNAL_HERTZ = 50;
  public static final boolean PRE_SPIN_DEFAULT_ENABLED = true;
  public static final double PRE_SHIFT_SPINUP_RadPS = Units.rotationsPerMinuteToRadiansPerSecond(1600);
  public static final Translation2d ROBOT_TO_SHOOTER_METERS = new Translation2d(Units.inchesToMeters(-7.115106), 0);
  public static final double SHOOTING_VELOCITY_TOLERANCE = 40;
  public static final double PASSING_VELOCITY_TOLERANCE = 40;
  // COR offset: rotate around shooter when nearly aligned to break feedback loop
  public static final double SOTM_COR_MIN_ERROR_DEG = 10.0;
  public static final double SOTM_COR_MAX_ERROR_DEG = 30.0;
  // Polar velocity limit: max angular rate of robot orbiting hub (rad/s)
  public static final double SOTM_MAX_POLAR_VELOCITY_RADPS = 0.8;
  // Low-pass filter alpha for PID omega (0-1, lower = more filtering)
  // alpha ≈ dt / (tau + dt), where tau = 0.1s and dt = 0.02s → alpha ≈ 0.167
  public static final double SOTM_OMEGA_FILTER_ALPHA = 0.9;
  public static final double SOTM_PHASE_DELAY_SECONDS = 0.03;
  public static final double SOTM_VIRTUAL_HUB_TOLERANCE_METERS = 0.1;
  public static final int SOTM_MAX_TOF_ITERATIONS = 20;
  public static final double SOTM_CONVERGENCE_RATIO = 0.8;

  // ====MOTOR CONFIGS====
  private static final TalonFXConfiguration LEADER_FX_CONFIG = new TalonFXConfiguration()
      .withSlot0(new Slot0Configs().withKP(4).withKI(0.0).withKD(0.0)
          .withKG(0.0).withKS(9.5).withKV(0.117).withKA(0.0))
      .withMotionMagic(new MotionMagicConfigs().withMotionMagicCruiseVelocity(300)
          .withMotionMagicAcceleration(9999).withMotionMagicJerk(0))
      .withFeedback(new FeedbackConfigs().withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor)
          .withRotorToSensorRatio(1 / (ROTOR_TO_SHOOTER_GEAR_RATIO / SENSOR_TO_SHOOTER_GEAR_RATIO))
          .withSensorToMechanismRatio(1 / SENSOR_TO_SHOOTER_GEAR_RATIO))
      .withMotorOutput(new MotorOutputConfigs().withInverted(InvertedValue.CounterClockwise_Positive)
          .withNeutralMode(NeutralModeValue.Coast).withPeakReverseDutyCycle(0))
      .withTorqueCurrent(new TorqueCurrentConfigs().withPeakReverseTorqueCurrent(-10))
      .withVoltage(new VoltageConfigs().withPeakForwardVoltage(12).withPeakReverseVoltage(-12))
      .withCurrentLimits(new CurrentLimitsConfigs().withStatorCurrentLimitEnable(true)
          .withStatorCurrentLimit(80).withSupplyCurrentLimitEnable(true)
          .withSupplyCurrentLimit(35));

  static {
    SHOOTER_CONFIG.name = "Shooter";
    SHOOTER_CONFIG.unit = SubsystemUnit.RADIANS;
    SHOOTER_CONFIG.momentOfInertia = 0.0027233;
    SHOOTER_CONFIG.unitToRotorRatio = UNITS_TO_SHOOTER_RATIO;
    SHOOTER_CONFIG.followMode = FollowMode.FOLLOW;

    SHOOTER_LEADER_CONFIG.name = "Leader";
    SHOOTER_LEADER_CONFIG.talonCANID = new CANDeviceId(40, ConfigConstants.ROBOT_CONFIG.s0CANBus());
    SHOOTER_LEADER_CONFIG.fxConfig = LEADER_FX_CONFIG;
    SHOOTER_LEADER_CONFIG.kSignalUpdateHertz = SHOOTER_UPDATE_SIGNAL_HERTZ;

    SHOOTER_FOLLOWER_CONFIG.name = "Follower";
    SHOOTER_FOLLOWER_CONFIG.talonCANID = new CANDeviceId(45, ConfigConstants.ROBOT_CONFIG.s0CANBus());
    SHOOTER_FOLLOWER_CONFIG.fxConfig = CTREUtil.invertedClone(LEADER_FX_CONFIG);;

    SHOOTER_FOLLOWER2_CONFIG.name = "Follower2";
    SHOOTER_FOLLOWER2_CONFIG.talonCANID = new CANDeviceId(44, ConfigConstants.ROBOT_CONFIG.s0CANBus());
    SHOOTER_FOLLOWER2_CONFIG.fxConfig = CTREUtil.invertedClone(LEADER_FX_CONFIG);;

    SHOOTER_FOLLOWER3_CONFIG.name = "Follower3";
    SHOOTER_FOLLOWER3_CONFIG.talonCANID = new CANDeviceId(46, ConfigConstants.ROBOT_CONFIG.s0CANBus());
    SHOOTER_FOLLOWER3_CONFIG.fxConfig = CTREUtil.invertedClone(LEADER_FX_CONFIG);;
  }
}
