package frc.robot.subsystems.shooter;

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
import frc.config.ConfigConstants;
import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.SubsystemUnit;
import frc.lib.subsystems.real.FlywheelSubsystemConfig;
import frc.lib.subsystems.real.ServoMotorSubsystemWithFollowersConfig;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.Units;

public class ShooterConstants {
  // Licensed FOC voltage operation; retain the non-FOC model for comparisons.
  public static final ShooterModel MODEL = ShooterModel.FOC;
  // ======Master Config====
  public static final FlywheelSubsystemConfig kShooterConfig = new FlywheelSubsystemConfig();
  // ======Follower Configs=======
  public static final FlywheelSubsystemConfig.FlywheelFollowerConfig kShooterFollowerConfig =
      new FlywheelSubsystemConfig.FlywheelFollowerConfig();
  public static final FlywheelSubsystemConfig.FlywheelFollowerConfig kShooterFollower2Config =
      new FlywheelSubsystemConfig.FlywheelFollowerConfig();
  public static final FlywheelSubsystemConfig.FlywheelFollowerConfig kShooterFollower3Config =
      new FlywheelSubsystemConfig.FlywheelFollowerConfig();

  // ====CAN IDs====
  public static final int shooterMasterRightID = 40; // right
  public static final int shooterFollowerID = 45; // middle
  public static final int shooterFollower2ID = 44; // top
  public static final int shooterFollower3ID = 46; // bottom

  // Voltage Slot0: kS in V; kV and kP in V/(mechanism rev/s).
  // FOC forward validation passed 2026-10-04, 400-3200 RPM; ball recovery still needs testing.
  // See shooter-foc-voltage-tuning-result-2026-10-04.json; source gains are rounded by the
  // operator.
  // Current-based gains from the former TorqueCurrentFOC loop are not compatible.
  public static final boolean VOLTAGE_GAINS_VALIDATED = true;
  private static final double Tunable_Shooter_kP = 4;
  private static final double Tunable_Shooter_kI = 0.0;
  private static final double Tunable_Shooter_kD = 0.0;
  private static final double Tunable_Shooter_kG = 0.0;
  private static final double Tunable_Shooter_kS = 9.5;
  private static final double Tunable_Shooter_kV = 0.117;
  private static final double Tunable_Shooter_kA = 0.0;

  // ====Motion Magic====
  private static final double Tunable_Shooter_Velo = 300;
  private static final double Tunable_Shooter_Accel = 9999; // 9999 is the maximum value for this
  private static final double Tunable_Shooter_Jerk = 0; // 0 turns off jerk control.
  // ====Misc====
  public static final double kShooterMomentOfInertia = MODEL.momentOfInertia();
  public static final double kShooterCurrentLimitAmps = 45;
  public static final double kShooterStatorCurrentLimitAmps = 80;
  /** Extra torque current on the FOC velocity request while the feeder runs forward. */
  public static final double kFeedingStaticFeedforwardAmps = 6.0;
  // Keep status traffic within the native CAN bus budget while meeting tuning's 200 Hz minimum.
  public static final double kShooterUpdateSignalHertz = 50;
  public static final boolean isShooterPreSpinUp = true;
  // ====GEAR RATIOS====
  // First-trial motor package: all four X44 motors drive the flywheel at 1:1.
  private static final double kRotorToShooterGearRatio = 1.0;
  private static final double kSensorToShooterGearRatio =
      kRotorToShooterGearRatio; // Sensor is the motor encoder, which is on the rotor
  private static final double kUnitsToShooterRatio =
      Units.rotationsToRadians(1); // CTRE stuff reports in mechanism rotations, we want radians
  // ====OTHER====
  public static final double CHECK_BALL_DIFFERENCE = 1.0; // Temp
  public static final double PRE_SHIFT_SPINUP_TIME_SECONDS = 3.0;
  public static final double PRE_SHIFT_SPINUP_RadPS =
      (Units.rotationsPerMinuteToRadiansPerSecond(1600));
  public static final Translation2d robotToShooterMeters =
      new Translation2d(Units.inchesToMeters(-7.115106), 0); // TODO: calibrate on Sandspit
  public static final double velocitySetpointTolerance = 40;
  public static final double passingVelocitySetpointTolerance = 40;
  // Overall shooter direction; follower inversion remains relative to this leader direction.
  public static final InvertedValue DIRECTION = InvertedValue.CounterClockwise_Positive;
  // Match Opposed follower mode during neutral transitions to keep encoder polarity consistent.
  private static final InvertedValue FOLLOWER_DIRECTION =
      DIRECTION == InvertedValue.Clockwise_Positive
          ? InvertedValue.CounterClockwise_Positive
          : InvertedValue.Clockwise_Positive;
  // COR offset: rotate around shooter when nearly aligned to break feedback loop
  public static final double driveLaunchCORMinErrorDeg = 10.0;
  public static final double driveLaunchCORMaxErrorDeg = 30.0;

  // Polar velocity limit: max angular rate of robot orbiting hub (rad/s)
  public static final double driveLaunchMaxPolarVelocityRadPerSec = 0.8;

  // Low-pass filter alpha for PID omega (0-1, lower = more filtering)
  // alpha ≈ dt / (tau + dt), where tau = 0.1s and dt = 0.02s → alpha ≈ 0.167
  public static final double omegaFilterAlpha = 0.9;

  // ====MOTOR CONFIGS====
  private static final TalonFXConfiguration shooterFXConfig =
      new TalonFXConfiguration()
          .withSlot0(
              new Slot0Configs()
                  .withKP(Tunable_Shooter_kP)
                  .withKI(Tunable_Shooter_kI)
                  .withKD(Tunable_Shooter_kD)
                  .withKG(Tunable_Shooter_kG)
                  .withKS(Tunable_Shooter_kS)
                  .withKV(Tunable_Shooter_kV)
                  .withKA(Tunable_Shooter_kA))
          .withFeedback(
              new FeedbackConfigs()
                  .withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor)
                  .withRotorToSensorRatio(
                      1 / (kRotorToShooterGearRatio / kSensorToShooterGearRatio))
                  .withSensorToMechanismRatio(1 / kSensorToShooterGearRatio))
          .withMotionMagic(
              new MotionMagicConfigs()
                  .withMotionMagicCruiseVelocity(Tunable_Shooter_Velo)
                  .withMotionMagicAcceleration(Tunable_Shooter_Accel)
                  .withMotionMagicJerk(Tunable_Shooter_Jerk))
          .withMotorOutput(
              new MotorOutputConfigs()
                  .withInverted(DIRECTION)
                  .withNeutralMode(NeutralModeValue.Coast)
                  .withPeakReverseDutyCycle(-0.1))
          .withTorqueCurrent(new TorqueCurrentConfigs().withPeakReverseTorqueCurrent(-10))
          .withVoltage(new VoltageConfigs().withPeakForwardVoltage(12).withPeakReverseVoltage(-12))
          .withCurrentLimits(
              new CurrentLimitsConfigs()
                  .withStatorCurrentLimitEnable(true)
                  .withStatorCurrentLimit(kShooterStatorCurrentLimitAmps)
                  .withSupplyCurrentLimitEnable(true)
                  .withSupplyCurrentLimit(kShooterCurrentLimitAmps));

  public static final double phaseDelaySeconds = 0.03;
  public static final double virtualHubEndingToleranceMeters = 0.1;
  public static final int maxTOFIterations = 20;
  public static final double convergenceRatio = 0.8;
  public static final double kTOFDerivativeEpsilon = 0.0001;
  public static final int maxNewtonIterations = 10;
  public static double epsilon = 0.1;
  public static final double shooterRevTime = 0.25;

  static {
    kShooterConfig.name = "Shooter";
    kShooterConfig.gainTuningNamespace = "VoltageFOCGains";
    kShooterConfig.voltageFOCEnabled = true;
    kShooterConfig.unit = SubsystemUnit.RADIANS;
    kShooterConfig.talonCANID =
        new CANDeviceId(shooterMasterRightID, ConfigConstants.ROBOT_CONFIG.s1CANBus());
    kShooterConfig.fxConfig = shooterFXConfig;
    kShooterConfig.motorType = MODEL.motorType();
    kShooterConfig.momentOfInertia = kShooterMomentOfInertia;
    kShooterConfig.unitToRotorRatio = kUnitsToShooterRatio;
    kShooterConfig.kSignalUpdateHertz = kShooterUpdateSignalHertz;
    kShooterConfig.velocitySetpointTolerance = velocitySetpointTolerance;

    kShooterConfig.followers =
        new ServoMotorSubsystemWithFollowersConfig.FollowerConfig[] {
          kShooterFollowerConfig, kShooterFollower2Config, kShooterFollower3Config
        };
  }

  static {
    kShooterFollowerConfig.name = "ShooterFollower";
    kShooterFollowerConfig.talonCANID =
        new CANDeviceId(shooterFollowerID, ConfigConstants.ROBOT_CONFIG.s1CANBus());
    kShooterFollowerConfig.motorType = MODEL.motorType();
    kShooterFollowerConfig.momentOfInertia = kShooterMomentOfInertia;
    kShooterFollowerConfig.unitToRotorRatio = kUnitsToShooterRatio;

    kShooterFollowerConfig.inverted = true;

    kShooterFollowerConfig.fxConfig.MotorOutput.Inverted = FOLLOWER_DIRECTION;
    kShooterFollowerConfig.fxConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    kShooterFollowerConfig.fxConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    kShooterFollowerConfig.fxConfig.CurrentLimits.StatorCurrentLimit =
        kShooterStatorCurrentLimitAmps;
    kShooterFollowerConfig.fxConfig.Voltage.PeakForwardVoltage = 8;
    kShooterFollowerConfig.fxConfig.Voltage.PeakReverseVoltage = -8;
    kShooterFollowerConfig.fxConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    kShooterFollowerConfig.fxConfig.CurrentLimits.SupplyCurrentLimit = kShooterCurrentLimitAmps;
    kShooterFollowerConfig.fxConfig.Feedback.SensorToMechanismRatio = 1 / kSensorToShooterGearRatio;
  }

  static {
    kShooterFollower2Config.name = "ShooterFollower2";
    kShooterFollower2Config.talonCANID =
        new CANDeviceId(shooterFollower2ID, ConfigConstants.ROBOT_CONFIG.s1CANBus());
    kShooterFollower2Config.motorType = MODEL.motorType();
    kShooterFollower2Config.momentOfInertia = kShooterMomentOfInertia;
    kShooterFollower2Config.unitToRotorRatio = kUnitsToShooterRatio;

    kShooterFollower2Config.inverted = true;

    kShooterFollower2Config.fxConfig.MotorOutput.Inverted = FOLLOWER_DIRECTION;
    kShooterFollower2Config.fxConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    kShooterFollower2Config.fxConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    kShooterFollower2Config.fxConfig.CurrentLimits.StatorCurrentLimit =
        kShooterStatorCurrentLimitAmps;
    kShooterFollower2Config.fxConfig.Voltage.PeakForwardVoltage = 8;
    kShooterFollower2Config.fxConfig.Voltage.PeakReverseVoltage = -8;
    kShooterFollower2Config.fxConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    kShooterFollower2Config.fxConfig.CurrentLimits.SupplyCurrentLimit = kShooterCurrentLimitAmps;
    kShooterFollower2Config.fxConfig.Feedback.SensorToMechanismRatio =
        1 / kSensorToShooterGearRatio;
  }

  static {
    kShooterFollower3Config.name = "ShooterFollower3";
    kShooterFollower3Config.talonCANID =
        new CANDeviceId(shooterFollower3ID, ConfigConstants.ROBOT_CONFIG.s1CANBus());
    kShooterFollower3Config.motorType = MODEL.motorType();
    kShooterFollower3Config.momentOfInertia = kShooterMomentOfInertia;
    kShooterFollower3Config.unitToRotorRatio = kUnitsToShooterRatio;

    kShooterFollower3Config.inverted = true;

    kShooterFollower3Config.fxConfig.MotorOutput.Inverted = FOLLOWER_DIRECTION;
    kShooterFollower3Config.fxConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    kShooterFollower3Config.fxConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    kShooterFollower3Config.fxConfig.CurrentLimits.StatorCurrentLimit =
        kShooterStatorCurrentLimitAmps;
    kShooterFollower3Config.fxConfig.Voltage.PeakForwardVoltage = 8;
    kShooterFollower3Config.fxConfig.Voltage.PeakReverseVoltage = -8;
    kShooterFollower3Config.fxConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    kShooterFollower3Config.fxConfig.CurrentLimits.SupplyCurrentLimit = kShooterCurrentLimitAmps;
    kShooterFollower3Config.fxConfig.Feedback.SensorToMechanismRatio =
        1 / kSensorToShooterGearRatio;
  }
}
