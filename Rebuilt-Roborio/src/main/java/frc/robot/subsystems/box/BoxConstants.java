package frc.robot.subsystems.box;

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
import edu.wpi.first.math.util.Units;
import frc.config.ConfigConstants;
import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.SubsystemUnit;
import frc.lib.subsystems.TalonFXMotorType;
import frc.lib.subsystems.real.ServoMotorSubsystemConfig;

public class BoxConstants {
    // ==================== Climber Elevator ====================\\
    public static final ServoMotorSubsystemConfig kBoxConfig = new ServoMotorSubsystemConfig();
    // ====CAN IDs ====
    public static final int kBoxID = 61; // TODO: update
    // ====Tunable Constants====
    private static final double Tunable_Box_kP = 50; // TODO: update
    private static final double Tunable_Box_kI = 0; // TODO: update
    private static final double Tunable_Box_kD = 0; // TODO: update
    private static final double Tunable_Box_kS = 0; // TODO: update
    private static final double Tunable_Box_kG = 0; // TODO: update
    private static final double Tunable_Box_kV = 0; // TODO: update
    private static final double Tunable_Box_kA = 0; // TODO: update
    // ====Motion Magic====
    private static final double Tunable_Box_Velo = 300; // TODO: update
    private static final double Tunable_Box_Accel = 3000; // TODO: update
    private static final double Tunable_Box_Jerk = 10000; // TODO: update
    // ====MISC====
    private static final double kBoxMomentOfInertia = 0.0001; // TODO: update
    private static final double kBoxCurrentLimitAmps = 80; // TODO: update

    // ====LIMITS====
    private static final double kUpLimit = Units.inchesToMeters(8.4); // TODO: update
    private static final double kDownLimit = 0.0; // TODO: update
    // ====GEAR RATIOS====
    private static final double kRotorToBoxGearRatio = (9.0 / 48.0) * (18.0 / 48.0) * (18.0 / 62.0);
    public static final double kSensorToBoxGearRatio =
            kRotorToBoxGearRatio; // Sensor is the motor encoder, which is on the rotor
    public static final double kBoxDrumRadiusMeters = Units.inchesToMeters(1.757) / 2.0;
    public static final double kUnitsToBoxRatio = ((2.0 * Math.PI) * (kBoxDrumRadiusMeters));

    public static final double BOX_EXTENSTION_POSITION_METERS = kUpLimit; // TODO: update
    public static final double BOX_STOW_POSITION_METERS = kDownLimit; // TODO: update
    public static final double BOX_CLIMBED_POSITION_METERS = Units.inchesToMeters(2.75); // TODO: update
    public static final double BOX_POSITION_TOLERANCE_METERS = Units.inchesToMeters(0.2); // TODO: update

    public static final double kBoxElevatorStalledAmps = 90;
    public static final double kBoxVelocityRadPS = 0.1;

    public static final double BOX_STOW_BACKOFF_METERS = Units.inchesToMeters(1.0); // TODO: tune
    private static final TalonFXConfiguration boxFXConfig = new TalonFXConfiguration()
            .withSlot0(new Slot0Configs()
                    .withKP(Tunable_Box_kP)
                    .withKI(Tunable_Box_kI)
                    .withKD(Tunable_Box_kD)
                    .withKG(Tunable_Box_kG)
                    .withKS(Tunable_Box_kS)
                    .withKV(Tunable_Box_kV)
                    .withKA(Tunable_Box_kA)
                    .withGravityType(GravityTypeValue.Elevator_Static))
            .withFeedback(new FeedbackConfigs()
                    .withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor)
                    .withRotorToSensorRatio(1 / (kRotorToBoxGearRatio / kSensorToBoxGearRatio))
                    .withSensorToMechanismRatio(1 / (kSensorToBoxGearRatio)))
            .withSoftwareLimitSwitch(new SoftwareLimitSwitchConfigs()
                    .withForwardSoftLimitEnable(true)
                    .withReverseSoftLimitEnable(true)
                    .withForwardSoftLimitThreshold(
                            Math.max(((kUpLimit) / kUnitsToBoxRatio), ((kDownLimit) / kUnitsToBoxRatio)))
                    .withReverseSoftLimitThreshold(
                            Math.min(((kUpLimit) / kUnitsToBoxRatio), ((kDownLimit) / kUnitsToBoxRatio))))
            .withMotionMagic(new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(Tunable_Box_Velo)
                    .withMotionMagicAcceleration(Tunable_Box_Accel)
                    .withMotionMagicJerk(Tunable_Box_Jerk))
            .withMotorOutput(new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Brake)
                    .withInverted(InvertedValue.Clockwise_Positive))
            .withCurrentLimits(new CurrentLimitsConfigs()
                    .withSupplyCurrentLimitEnable(true)
                    .withSupplyCurrentLimit(kBoxCurrentLimitAmps));
    public static final double zeroBoxDeadlineSeconds = 3;
    public static final double zeroBoxPosition = Units.inchesToMeters(-0.1);
    public static final double stalledDebounceSeconds = 0.3;

    static {
        kBoxConfig.name = "Box";
        kBoxConfig.unit = SubsystemUnit.METERS;
        kBoxConfig.talonCANID = new CANDeviceId(kBoxID, ConfigConstants.ROBOT_CONFIG.miscCANBus());
        kBoxConfig.fxConfig = boxFXConfig;
        kBoxConfig.motorType = TalonFXMotorType.KRAKEN_X60_FOC;
        kBoxConfig.momentOfInertia = kBoxMomentOfInertia;
        kBoxConfig.unitToRotorRatio = kUnitsToBoxRatio;
    }
}
