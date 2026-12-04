package first.robot.subsystems.feeder;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import first.lib.subsystems.config.CanRangeConfig;
import first.lib.subsystems.config.GenericSubsystemConfig.FollowMode;
import first.lib.subsystems.config.GenericSubsystemConfig.GenericMotorConfig;
import first.lib.subsystems.config.GenericSubsystemWithCanRangesConfig;
import first.lib.subsystems.util.CANBusId;
import first.lib.subsystems.util.CANDeviceId;
import first.lib.subsystems.util.SubsystemUnit;
import first.lib.subsystems.util.TalonFXMotorType;
import first.lib.util.CTREUtil;
import org.wpilib.math.util.Units;

public class FeederConstants {
  public static final int RIGHT_ID = 20;
  public static final int LEFT_ID = 21;
  public static final int CANRANGE_ID = 22;
  public static final int FRONT_CANRANGE_ID = 23;

  public static final double ROLLER_MOI = 0.001;
  public static final double ROLLER_GEAR_RATIO = 1.0 / 4.0;
  // No mechanism ratio on the roller Talons: they report rotor rotations; the subsystem works in roller radians.
  public static final double ROLLER_RADIANS_PER_ROTOR_ROTATION = Units.rotationsToRadians(ROLLER_GEAR_RATIO);

  public static final double ROLLER_CURRENT_LIMIT_AMPS = 40;
  public static final double STALLED_CURRENT = 1000.0;
  public static final double STALLED_RPS = 0.0;
  public static final double DEJAM_DURATION_SECONDS = 0.05;
  public static final double DEJAM_DEBOUNCE_SECONDS = 0.1;

  // Right (20) leads; left (21) follows it, opposed.
  public static final GenericSubsystemWithCanRangesConfig kFeederConfig = new GenericSubsystemWithCanRangesConfig();
  private static final GenericMotorConfig kFeederRightConfig = kFeederConfig.addLeadMotorConfig();
  private static final GenericMotorConfig kFeederLeftConfig = kFeederConfig.addMotorConfig();
  public static final CanRangeConfig kCanRangeConfig = kFeederConfig.addCanRangeConfig(); // canRange 0: back
  public static final CanRangeConfig kFrontCanRangeConfig = kFeederConfig.addCanRangeConfig(); // canRange 1: front

  public static final TalonFXConfiguration ROLLER_TALON_CONFIG = new TalonFXConfiguration()
      .withMotorOutput(
          new MotorOutputConfigs()
              .withInverted(InvertedValue.CounterClockwise_Positive)
              .withNeutralMode(NeutralModeValue.Brake))
      .withCurrentLimits(
          new CurrentLimitsConfigs()
              .withSupplyCurrentLimitEnable(true)
              .withSupplyCurrentLimit(ROLLER_CURRENT_LIMIT_AMPS));

  public static final CANrangeConfiguration CANRANGE_CONFIG = new CANrangeConfiguration()
      .withFovParams(new FovParamsConfigs().withFOVRangeX(6.75).withFOVRangeY(6.75))
      .withProximityParams(
          new ProximityParamsConfigs()
              .withMinSignalStrengthForValidMeasurement(30000)
              .withProximityThreshold(Units.inchesToMeters(4))
              .withProximityHysteresis(0.006));

  public static final double FEEDER_IN_VOLTS = 12.0;
  public static final double FEEDER_OUT_VOLTS = -12.0;
  public static final double FEEDER_STOP_VOLTS = 0.0;

  static {
    kFeederConfig.name = "Feeder";
    kFeederConfig.unit = SubsystemUnit.RADIANS;
    kFeederConfig.unitToRotorRatio = ROLLER_RADIANS_PER_ROTOR_ROTATION;
    kFeederConfig.momentOfInertia = ROLLER_MOI;
    kFeederConfig.followMode = FollowMode.FOLLOW;

    kFeederRightConfig.name = "Feeder Right";
    kFeederRightConfig.talonCANID = new CANDeviceId(RIGHT_ID, CANBusId.MISC);
    kFeederRightConfig.fxConfig = ROLLER_TALON_CONFIG;
    kFeederRightConfig.motorType = TalonFXMotorType.KRAKEN_X60_FOC;
    kFeederLeftConfig.name = "Feeder Left";
    kFeederLeftConfig.talonCANID = new CANDeviceId(LEFT_ID, CANBusId.MISC);
    kFeederLeftConfig.fxConfig = CTREUtil.invertedClone(ROLLER_TALON_CONFIG); // opposite inversion: follows opposed
    kFeederLeftConfig.motorType = TalonFXMotorType.KRAKEN_X60_FOC;

    kCanRangeConfig.CANID = new CANDeviceId(CANRANGE_ID, CANBusId.MISC);
    kCanRangeConfig.name = "FeederCanRange";
    kCanRangeConfig.config = CANRANGE_CONFIG;
    kFrontCanRangeConfig.CANID = new CANDeviceId(FRONT_CANRANGE_ID, CANBusId.MISC);
    kFrontCanRangeConfig.name = "FeederFrontCanRange";
    kFrontCanRangeConfig.config = CANRANGE_CONFIG;
  }

}
