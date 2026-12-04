package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TorqueCurrentConfigs;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import frc.config.ConfigConstants;
import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.SubsystemUnit;
import frc.lib.subsystems.TalonFXMotorType;
import frc.lib.subsystems.real.FlywheelSubsystemConfig;
import frc.lib.subsystems.real.ServoMotorSubsystemWithFollowersConfig;

public class ShooterConstants {
    // ======Master Config====
    public static final FlywheelSubsystemConfig kShooterConfig = new FlywheelSubsystemConfig();
    // ======Follower Configs=======
    public static final FlywheelSubsystemConfig.FlywheelFollowerConfig kShooterFollowerConfig =
            new FlywheelSubsystemConfig.FlywheelFollowerConfig();

    // ====CAN IDs====
    public static final int shooterMasterRightID = 40;
    public static final int shooterFollowerID = 42;
    // ====Tunable Constants====
    private static final double Tunable_Shooter_kP = 5000; // TODO: calibrate on Sandspit
    private static final double Tunable_Shooter_kI = 0.5; // TODO: calibrate on Sandspit
    private static final double Tunable_Shooter_kD = 0.0; // TODO: calibrate on Sandspit
    private static final double Tunable_Shooter_kG = 0.0; // TODO: calibrSate on Sandspit
    static final double Tunable_Shooter_kS = 4.855; // TODO: calibrate on Sandspit
    static final double Tunable_Shooter_kV = 0.236; // TODO: calibrate on Sandspit
    private static final double Tunable_Shooter_kA = 0.0; // TODO: calibrate on Sandspit
    // ====Recovery Slot (Slot1) gains — used when |error| > enter threshold so the loop
    // can drive hard back to setpoint after a per-ball impulse disturbance.====
    public static final double Tunable_Shooter_Recovery_kP = 30; // 22.0;
    public static final double Tunable_Shooter_Recovery_kI = 0.0;
    public static final double Tunable_Shooter_Recovery_kD = 0.0;
    public static final int RECOVERY_SLOT_INDEX = 1;
    public static final double RECOVERY_SLOT_ENTER_ERROR_RAD_PS = Units.rotationsPerMinuteToRadiansPerSecond(50);
    public static final double RECOVERY_SLOT_EXIT_ERROR_RAD_PS = Units.rotationsPerMinuteToRadiansPerSecond(40);

    // ====Motion Magic====
    private static final double Tunable_Shooter_Velo = 300;
    private static final double Tunable_Shooter_Accel = 9999; // 9999 is the maximum value for this
    private static final double Tunable_Shooter_Jerk = 0; // 0 turns off jerk control.
    // ====Misc====
    public static final double kShooterMomentOfInertia = 0.0027233;
    public static final double kShooterCurrentLimitAmps = 40;
    public static final double kShooterUpdateSignalHertz = 1000;
    public static final boolean isShooterPreSpinUp = false;
    // ====GEAR RATIOS====
    // 23T motor pinion drives 43T flywheel pulley (motor spins = 43/24 ≈  faster than flywheel)
    private static final double kRotorToShooterGearRatio = 24.0 / 43.0;
    private static final double kSensorToShooterGearRatio =
            kRotorToShooterGearRatio; // Sensor is the motor encoder, which is on the rotor
    private static final double kUnitsToShooterRatio =
            Units.rotationsToRadians(1); // CTRE stuff reports in mechanism rotations, we want radians
    // ====OTHER====
    public static final double CHECK_BALL_DIFFERENCE = 1.0; // Temp
    public static final double PRE_SHIFT_SPINUP_TIME_SECONDS = 3.0;
    public static final double PRE_SHIFT_SPINUP_RadPS = (Units.rotationsPerMinuteToRadiansPerSecond(1600));
    public static final Translation2d robotToShooterMeters =
            new Translation2d(Units.inchesToMeters(-7.115106), 0); // TODO: calibrate on Sandspit
    public static final double velocitySetpointTolerance = 10;
    public static final double passingVelocitySetpointTolerance = 10;
    public static final InvertedValue DIRECTION = InvertedValue.Clockwise_Positive;
    // COR offset: rotate around shooter when nearly aligned to break feedback loop
    public static final double driveLaunchCORMinErrorDeg = 10.0;
    public static final double driveLaunchCORMaxErrorDeg = 30.0;

    // Polar velocity limit: max angular rate of robot orbiting hub (rad/s)
    public static final double driveLaunchMaxPolarVelocityRadPerSec = 0.8;

    // Low-pass filter alpha for PID omega (0-1, lower = more filtering)
    // alpha ≈ dt / (tau + dt), where tau = 0.1s and dt = 0.02s → alpha ≈ 0.167
    public static final double omegaFilterAlpha = 0.9;

    // ====MOTOR CONFIGS====
    private static final TalonFXConfiguration shooterFXConfig = new TalonFXConfiguration()
            .withSlot0(new Slot0Configs()
                    .withKP(Tunable_Shooter_kP)
                    .withKI(Tunable_Shooter_kI)
                    .withKD(Tunable_Shooter_kD)
                    .withKG(Tunable_Shooter_kG)
                    .withKS(Tunable_Shooter_kS)
                    .withKV(Tunable_Shooter_kV)
                    .withKA(Tunable_Shooter_kA))
            .withSlot1(new Slot1Configs()
                    .withKP(Tunable_Shooter_Recovery_kP)
                    .withKI(Tunable_Shooter_Recovery_kI)
                    .withKD(Tunable_Shooter_Recovery_kD)
                    .withKS(Tunable_Shooter_kS)
                    .withKV(Tunable_Shooter_kV))
            .withFeedback(new FeedbackConfigs()
                    .withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor)
                    .withRotorToSensorRatio(1 / (kRotorToShooterGearRatio / kSensorToShooterGearRatio))
                    .withSensorToMechanismRatio(1 / kSensorToShooterGearRatio))
            .withMotionMagic(new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(Tunable_Shooter_Velo)
                    .withMotionMagicAcceleration(Tunable_Shooter_Accel)
                    .withMotionMagicJerk(Tunable_Shooter_Jerk))
            .withMotorOutput(new MotorOutputConfigs()
                    .withInverted(DIRECTION)
                    .withNeutralMode(NeutralModeValue.Coast)
                    .withPeakReverseDutyCycle(-0.1))
            .withTorqueCurrent(new TorqueCurrentConfigs().withPeakReverseTorqueCurrent(-10))
            .withVoltage(new VoltageConfigs().withPeakReverseVoltage(-3))
            .withCurrentLimits(new CurrentLimitsConfigs()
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
        kShooterConfig.unit = SubsystemUnit.RADIANS;
        kShooterConfig.talonCANID = new CANDeviceId(shooterMasterRightID, ConfigConstants.ROBOT_CONFIG.miscCANBus());
        kShooterConfig.fxConfig = shooterFXConfig;
        kShooterConfig.motorType = TalonFXMotorType.KRAKEN_X60_FOC;
        kShooterConfig.momentOfInertia = kShooterMomentOfInertia;
        kShooterConfig.unitToRotorRatio = kUnitsToShooterRatio;
        kShooterConfig.kSignalUpdateHertz = kShooterUpdateSignalHertz;
        kShooterConfig.velocitySetpointTolerance = velocitySetpointTolerance;
        kShooterConfig.useAutoTuneThread = false;

        kShooterConfig.followers = new ServoMotorSubsystemWithFollowersConfig.FollowerConfig[] {kShooterFollowerConfig};
    }

    static {
        kShooterFollowerConfig.name = "ShooterFollower";
        kShooterFollowerConfig.talonCANID =
                new CANDeviceId(shooterFollowerID, ConfigConstants.ROBOT_CONFIG.miscCANBus());
        kShooterFollowerConfig.motorType = TalonFXMotorType.KRAKEN_X60_FOC;
        kShooterFollowerConfig.momentOfInertia = kShooterMomentOfInertia;
        kShooterFollowerConfig.unitToRotorRatio = kUnitsToShooterRatio;

        kShooterFollowerConfig.inverted = false;

        kShooterFollowerConfig.fxConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        kShooterFollowerConfig.fxConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        kShooterFollowerConfig.fxConfig.CurrentLimits.SupplyCurrentLimit = kShooterCurrentLimitAmps;
        kShooterFollowerConfig.fxConfig.Feedback.SensorToMechanismRatio = 1 / kSensorToShooterGearRatio;
    }
}
