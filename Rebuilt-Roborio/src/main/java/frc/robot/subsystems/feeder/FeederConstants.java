package frc.robot.subsystems.feeder;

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
import edu.wpi.first.math.util.Units;
import frc.config.ConfigConstants;
import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.SubsystemUnit;
import frc.lib.subsystems.TalonFXMotorType;
import frc.lib.subsystems.real.FlywheelSubsystemConfig;
import frc.lib.subsystems.real.ServoMotorSubsystemWithFollowersConfig;

public class FeederConstants {
    // ======Master Config====
    public static final FlywheelSubsystemConfig kFeederConfig = new FlywheelSubsystemConfig();
    // ======Follower Configs======= (dummy; FlywheelSubsystem requires followers[0])
    public static final FlywheelSubsystemConfig.FlywheelFollowerConfig kFeederFollowerConfig =
            new FlywheelSubsystemConfig.FlywheelFollowerConfig();

    // ====CAN IDs====
    public static final int kFeederID = 41; // TODO confirm motor ID on-robot
    // Dummy follower ID; always disabled at build time. Not wired to physical hardware.
    public static final int kFeederFollowerID = 0;

    // ====Tunable Constants====
    private static final double Tunable_Feeder_kP = 10.812;
    private static final double Tunable_Feeder_kI = 0.0;
    private static final double Tunable_Feeder_kD = 0.0;
    private static final double Tunable_Feeder_kG = 0.0;
    private static final double Tunable_Feeder_kS = 9.9777;
    private static final double Tunable_Feeder_kV = 0.067315;
    private static final double Tunable_Feeder_kA = 0.0;
    // ====Motion Magic====
    private static final double Tunable_Feeder_Velo = 300;
    private static final double Tunable_Feeder_Accel = 9999;
    private static final double Tunable_Feeder_Jerk = 0;
    // ====Misc====
    public static final double kFeederMomentOfInertia = 0.00001;
    public static final double kFeederCurrentLimitAmps = 80;
    public static final double kFeederUpdateSignalHertz = 1000;
    // ====GEAR RATIOS====
    private static final double kRotorToFeederGearRatio = 1.0;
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
    private static final TalonFXConfiguration feederFXConfig = new TalonFXConfiguration()
            .withSlot0(new Slot0Configs()
                    .withKP(Tunable_Feeder_kP)
                    .withKI(Tunable_Feeder_kI)
                    .withKD(Tunable_Feeder_kD)
                    .withKG(Tunable_Feeder_kG)
                    .withKS(Tunable_Feeder_kS)
                    .withKV(Tunable_Feeder_kV)
                    .withKA(Tunable_Feeder_kA))
            .withFeedback(new FeedbackConfigs()
                    .withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor)
                    .withRotorToSensorRatio(1 / (kRotorToFeederGearRatio / kSensorToFeederGearRatio))
                    .withSensorToMechanismRatio(1 / kSensorToFeederGearRatio))
            .withMotionMagic(new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(Tunable_Feeder_Velo)
                    .withMotionMagicAcceleration(Tunable_Feeder_Accel)
                    .withMotionMagicJerk(Tunable_Feeder_Jerk))
            .withMotorOutput(new MotorOutputConfigs()
                    .withInverted(DIRECTION)
                    .withNeutralMode(NeutralModeValue.Coast)
                    .withPeakReverseDutyCycle(-0.1))
            .withTorqueCurrent(new TorqueCurrentConfigs().withPeakReverseTorqueCurrent(-10))
            .withVoltage(new VoltageConfigs().withPeakReverseVoltage(-3))
            .withCurrentLimits(new CurrentLimitsConfigs()
                    .withSupplyCurrentLimitEnable(true)
                    .withSupplyCurrentLimit(kFeederCurrentLimitAmps));

    static {
        kFeederConfig.name = "Feeder";
        kFeederConfig.unit = SubsystemUnit.RADIANS;
        kFeederConfig.talonCANID = new CANDeviceId(kFeederID, ConfigConstants.ROBOT_CONFIG.miscCANBus());
        kFeederConfig.fxConfig = feederFXConfig;
        kFeederConfig.motorType = TalonFXMotorType.KRAKEN_X60_FOC;
        kFeederConfig.momentOfInertia = kFeederMomentOfInertia;
        kFeederConfig.unitToRotorRatio = kUnitsToFeederRatio;
        kFeederConfig.kSignalUpdateHertz = kFeederUpdateSignalHertz;
        kFeederConfig.velocitySetpointTolerance = velocitySetpointTolerance;
        kFeederConfig.useAutoTuneThread = false;

        kFeederConfig.followers = new ServoMotorSubsystemWithFollowersConfig.FollowerConfig[] {kFeederFollowerConfig};
    }

    static {
        // Single-motor feeder; this follower is always disabled in RobotContainer.buildFeeder().
        // Entry exists only because FlywheelSubsystem constructor dereferences followers[0].name.
        kFeederFollowerConfig.name = "FeederFollower";
        kFeederFollowerConfig.talonCANID =
                new CANDeviceId(kFeederFollowerID, ConfigConstants.ROBOT_CONFIG.miscCANBus());
        kFeederFollowerConfig.motorType = TalonFXMotorType.KRAKEN_X60_FOC;
        kFeederFollowerConfig.momentOfInertia = kFeederMomentOfInertia;
        kFeederFollowerConfig.unitToRotorRatio = kUnitsToFeederRatio;

        kFeederFollowerConfig.inverted = false;

        kFeederFollowerConfig.fxConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        kFeederFollowerConfig.fxConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        kFeederFollowerConfig.fxConfig.CurrentLimits.SupplyCurrentLimit = kFeederCurrentLimitAmps;
        kFeederFollowerConfig.fxConfig.Feedback.SensorToMechanismRatio = 1 / kSensorToFeederGearRatio;
    }
}
