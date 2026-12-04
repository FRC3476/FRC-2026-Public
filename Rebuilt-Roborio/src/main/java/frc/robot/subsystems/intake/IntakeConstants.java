package frc.robot.subsystems.intake;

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
import edu.wpi.first.math.util.Units;
import frc.config.ConfigConstants;
import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.SubsystemUnit;
import frc.lib.subsystems.TalonFXMotorType;
import frc.lib.subsystems.real.FlywheelSubsystemConfig;
import frc.lib.subsystems.real.ServoMotorSubsystemWithCanCoderConfig;
import frc.lib.subsystems.real.ServoMotorSubsystemWithFollowersConfig;

public class IntakeConstants {
    // ==================== Intake Roller ====================\
    public static final ServoMotorSubsystemWithFollowersConfig kIntakeRollerConfig =
            new ServoMotorSubsystemWithFollowersConfig();
    // ======Follower Configs=======
    public static final FlywheelSubsystemConfig.FlywheelFollowerConfig kIntakeRollerFollowerConfig =
            new FlywheelSubsystemConfig.FlywheelFollowerConfig();
    // ====CAN IDs====
    public static final int kRollerID = 30;
    public static final int kFollowerRollerID = 33;
    // ====Tunable Constants====
    private static final double Tunable_Roller_kP = 0.435; // TODO: calibrate on Sandspit
    private static final double Tunable_Roller_kI = 0.0; // TODO: calibrate on Sandspit
    private static final double Tunable_Roller_kD = 0.0; // TODO: calibrate on Sandspit
    private static final double Tunable_Roller_kG = 0.0; // TODO: calibrate on Sandspit
    private static final double Tunable_Roller_kS = 0.0; // TODO: calibrate on Sandspit
    private static final double Tunable_Roller_kV = 0.0; // TODO: calibrate on Sandspit
    private static final double Tunable_Roller_kA = 0.0; // TODO: calibrate on Sandspit
    // ====Motion Magic====
    private static final double Tunable_Roller_Velo = 300; // Todo
    private static final double Tunable_Roller_Accel = 9999; // 9999 is the maximum value for this
    private static final double Tunable_Roller_Jerk = 0; // 0 turns off jerk control. Jerk control evidently has issues.

    // ====MISC====
    private static final double kRollerMomentOfInertia = 0.001; // Todo
    private static final double kRollerCurrentLimitAmps = 40; // Todo
    // ====GEAR RATIOS====
    private static final double kRotorToRollerGearRatio = (12.0 / 20.0); // TODO: calibrate on Sandspit
    private static final double kSensorToRollerGearRatio =
            kRotorToRollerGearRatio; // Sensor is the motor encoder, which is on the rotor
    private static final double kUnitsToRollerRatio =
            Units.rotationsToRadians(1); // CTRE stuff reports in mechanism rotations, we want radians

    // ====MOTOR CONFIGS====
    private static final TalonFXConfiguration rollerFXConfig = new TalonFXConfiguration()
            .withSlot0(new Slot0Configs()
                    .withKP(Tunable_Roller_kP)
                    .withKI(Tunable_Roller_kI)
                    .withKD(Tunable_Roller_kD)
                    .withKG(Tunable_Roller_kG)
                    .withKS(Tunable_Roller_kS)
                    .withKV(Tunable_Roller_kV)
                    .withKA(Tunable_Roller_kA))
            .withFeedback(new FeedbackConfigs()
                    .withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor)
                    .withRotorToSensorRatio(1 / (kRotorToRollerGearRatio / kSensorToRollerGearRatio))
                    .withSensorToMechanismRatio(1 / kSensorToRollerGearRatio))
            .withMotionMagic(new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(Tunable_Roller_Velo)
                    .withMotionMagicAcceleration(Tunable_Roller_Accel)
                    .withMotionMagicJerk(Tunable_Roller_Jerk))
            .withTorqueCurrent(
                    new TorqueCurrentConfigs().withPeakForwardTorqueCurrent(120).withPeakReverseTorqueCurrent(-120))
            .withMotorOutput(new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Coast)
                    .withInverted(InvertedValue.Clockwise_Positive))
            .withCurrentLimits(new CurrentLimitsConfigs()
                    .withSupplyCurrentLimitEnable(true)
                    .withSupplyCurrentLimit(kRollerCurrentLimitAmps));

    static {
        kIntakeRollerConfig.name = "Intake Roller";
        kIntakeRollerConfig.unit = SubsystemUnit.RADIANS;
        kIntakeRollerConfig.talonCANID = new CANDeviceId(kRollerID, ConfigConstants.ROBOT_CONFIG.miscCANBus());
        kIntakeRollerConfig.fxConfig = rollerFXConfig;
        kIntakeRollerConfig.motorType = TalonFXMotorType.KRAKEN_X60;
        kIntakeRollerConfig.momentOfInertia = kRollerMomentOfInertia;
        kIntakeRollerConfig.unitToRotorRatio = kUnitsToRollerRatio;
        kIntakeRollerConfig.followers =
                new ServoMotorSubsystemWithFollowersConfig.FollowerConfig[] {kIntakeRollerFollowerConfig};
    }

    static {
        kIntakeRollerFollowerConfig.name = "IntakeRollerFollower";
        kIntakeRollerFollowerConfig.talonCANID =
                new CANDeviceId(kFollowerRollerID, ConfigConstants.ROBOT_CONFIG.miscCANBus());
        kIntakeRollerFollowerConfig.motorType = TalonFXMotorType.KRAKEN_X60;
        kIntakeRollerFollowerConfig.momentOfInertia = kRollerMomentOfInertia;
        kIntakeRollerFollowerConfig.unitToRotorRatio = kUnitsToRollerRatio;

        kIntakeRollerFollowerConfig.inverted = true;

        kIntakeRollerFollowerConfig.fxConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        kIntakeRollerFollowerConfig.fxConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        kIntakeRollerFollowerConfig.fxConfig.CurrentLimits.SupplyCurrentLimit = kRollerCurrentLimitAmps;
        kIntakeRollerFollowerConfig.fxConfig.Feedback.SensorToMechanismRatio = 1 / kSensorToRollerGearRatio;
    }

    // ==================== Intake Pivot ====================\\
    public static final ServoMotorSubsystemWithCanCoderConfig kIntakePivotConfig =
            new ServoMotorSubsystemWithCanCoderConfig();
    // ====CAN IDs====
    public static final int kPivotID = 31;
    public static final int kCanCoderID = 32;
    // ====Tunable Constants====
    // Position
    private static final double Tunable_Pivot_kP_Position = 70.0;
    private static final double Tunable_Pivot_kI_Position = 0.0;
    private static final double Tunable_Pivot_kD_Position = 3.0;
    private static final double Tunable_Pivot_kG_Position = 0.95;
    private static final double Tunable_Pivot_kS_Position = 0.47;
    private static final double Tunable_Pivot_kV_Position = 0.0;
    private static final double Tunable_Pivot_kA_Position = 0.0;

    // ====Motion Magic====
    private static final double Tunable_Pivot_Velo = 300;
    private static final double Tunable_Pivot_Accel = 9999; // 9999 is the maximum value for this
    private static final double Tunable_Pivot_Jerk = 0; // 0 turns off jerk control. Jerk control evidently has issues.
    // ====MISC====
    private static final double kPivotMomentOfInertia = 0.0053;
    private static final double kPivotCurrentLimitAmps = 80;
    private static final double kGravityArmPositionOffset =
            Units.radiansToRotations(-0.32); // TODO: calibrate on Sandspit
    public static final double positionSetpointTolerance = Units.degreesToRadians(5);
    private static final double Pivot_Slot1_kS = 3.0;

    public static final double kPivotToleranceRad = Units.degreesToRadians(2);

    public static final double kPivotPositionToBoxCrunch = Units.degreesToRadians(60);

    // ====LIMITS====
    public static final double kForwardLimitRad = Units.degreesToRadians(85);
    public static final double kReverseLimitRad = Units.degreesToRadians(-1);
    // ====GEAR RATIOS====
    private static final double kRotorToPivotGearRatio = (9.0 / 40.0) * (18.0 / 40.0) * (12.0 / 48.0);
    public static final double kSensorToPivotGearRatio = 1.0;
    public static final double kUnitsToPivotRatio =
            Units.rotationsToRadians(1); // CTRE stuff reports in mechanism rotations, we want radians
    // ====ENCODER====
    private static final double kPivotMagnetOffset = -0.16455078125; // TODO: calibrate on Sandspit
    //     public static final double kPivotMagnetDiscontinuityPointRotations =
    // CTREUtil.calculateCanCoderDiscontinuityPoint(
    //             kReverseLimitRad,
    //             kForwardLimitRad,
    //             (kForwardLimitRad + kReverseLimitRad) / 2.0,
    //             kSensorToPivotGearRatio,
    //             kUnitsToPivotRatio);
    // 0.611328125
    public static final double kPivotMagnetDiscontinuityPointRotations =
            0.4; // Calculated value from above function, but manually set this so that we can
    // adjust
    // the
    // precise values of kReverseLimitRad and kForwardLimitRad without changing the
    // discontinuity point

    // ====MOTOR CONFIGS====
    private static final TalonFXConfiguration pivotFXConfig = new TalonFXConfiguration()
            .withSlot0(new Slot0Configs()
                    .withKP(Tunable_Pivot_kP_Position)
                    .withKI(Tunable_Pivot_kI_Position)
                    .withKD(Tunable_Pivot_kD_Position)
                    .withKG(Tunable_Pivot_kG_Position)
                    .withKS(Tunable_Pivot_kS_Position)
                    .withKV(Tunable_Pivot_kV_Position)
                    .withKA(Tunable_Pivot_kA_Position)
                    .withGravityType(GravityTypeValue.Arm_Cosine)
                    .withGravityArmPositionOffset(kGravityArmPositionOffset))
            .withFeedback(new FeedbackConfigs()
                    .withFeedbackSensorSource(FeedbackSensorSourceValue.FusedCANcoder)
                    .withFeedbackRemoteSensorID(kCanCoderID)
                    .withRotorToSensorRatio(1 / (kRotorToPivotGearRatio / kSensorToPivotGearRatio))
                    .withSensorToMechanismRatio(1 / kSensorToPivotGearRatio))
            .withMotionMagic(new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(Tunable_Pivot_Velo)
                    .withMotionMagicAcceleration(Tunable_Pivot_Accel)
                    .withMotionMagicJerk(Tunable_Pivot_Jerk))
            .withMotorOutput(new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Brake)
                    .withInverted(InvertedValue.CounterClockwise_Positive))
            .withSoftwareLimitSwitch(new SoftwareLimitSwitchConfigs()
                    .withForwardSoftLimitEnable(true)
                    .withReverseSoftLimitEnable(true)
                    .withForwardSoftLimitThreshold(Units.radiansToRotations(kForwardLimitRad))
                    .withReverseSoftLimitThreshold(Units.radiansToRotations(kReverseLimitRad)))
            .withCurrentLimits(new CurrentLimitsConfigs()
                    .withSupplyCurrentLimitEnable(true)
                    .withSupplyCurrentLimit(kPivotCurrentLimitAmps))
            .withSlot1(new Slot1Configs()
                    .withKP(0.001)
                    .withKI(0.0)
                    .withKD(0.0)
                    .withKG(Tunable_Pivot_kG_Position)
                    .withKS(Pivot_Slot1_kS)
                    .withKV(0.0)
                    .withKA(0.0)
                    .withGravityType(GravityTypeValue.Arm_Cosine)
                    .withGravityArmPositionOffset(kGravityArmPositionOffset));

    // ====CANCODER CONFIGS====
    private static final CANcoderConfiguration pivotCanCoderConfig = new CANcoderConfiguration()
            .withMagnetSensor(new MagnetSensorConfigs()
                    .withMagnetOffset(kPivotMagnetOffset)
                    .withAbsoluteSensorDiscontinuityPoint(kPivotMagnetDiscontinuityPointRotations)
                    .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive));

    static {
        // ====MOTOR=====
        kIntakePivotConfig.name = "Intake Pivot";
        kIntakePivotConfig.unit = SubsystemUnit.RADIANS;
        kIntakePivotConfig.talonCANID = new CANDeviceId(kPivotID, ConfigConstants.ROBOT_CONFIG.miscCANBus());
        kIntakePivotConfig.fxConfig = pivotFXConfig;
        kIntakePivotConfig.motorType = TalonFXMotorType.KRAKEN_X44_FOC;
        kIntakePivotConfig.momentOfInertia = kPivotMomentOfInertia;
        kIntakePivotConfig.unitToRotorRatio = kUnitsToPivotRatio;
        kIntakePivotConfig.cancoderToUnitsRatio = kUnitsToPivotRatio * kSensorToPivotGearRatio;

        // ====CANCODER=====
        kIntakePivotConfig.canCoderConfig.CANID =
                new CANDeviceId(kCanCoderID, ConfigConstants.ROBOT_CONFIG.miscCANBus());
        kIntakePivotConfig.canCoderConfig.config = pivotCanCoderConfig;
        kIntakePivotConfig.isFusedCancoder = true;
        kIntakePivotConfig.ratioForSim = kRotorToPivotGearRatio;
        kIntakePivotConfig.cancoderUnitsForSim = kSensorToPivotGearRatio;
    }

    public static final double kIntakeDeployedAngleRad = Units.degreesToRadians(-1); // Todo: Update

    public static final double kIntakeEjectingAngleRad = Units.degreesToRadians(-1);

    public static final double kIntakeStowedAngleRad = Units.degreesToRadians(85); // Todo: Update
    public static final double kIntakePushingAngleRad = Units.degreesToRadians(50);

    public static final double kIntakePushingCurrentAmps = 30;

    public static final double kIntakeRollerSpeedVolts = 10; // Todo: Update

    public static final double kIntakePivotStalledAmps = 90; // todo: update
    public static final double kIntakePivotStalledVelocityRadPS = 0.0; // todo: update

    public static final double kIntakeRollerStalledAmps = 100; // todo: update
    public static final double kIntakeRollerVelocityRadPS = 0.0; // todo: update

    public static final double kIntakeBackOffRadians = Units.degreesToRadians(10);
}
