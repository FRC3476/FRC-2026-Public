package first.robot.subsystems.endeffector;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import first.lib.subsystems.config.CanRangeConfig;
import first.lib.subsystems.config.GenericSubsystemConfig.GenericMotorConfig;
import first.lib.subsystems.config.GenericSubsystemWithCanCoderConfig;
import first.lib.subsystems.config.GenericSubsystemWithCanRangesConfig;
import first.lib.subsystems.util.CANBusId;
import first.lib.subsystems.util.CANDeviceId;
import first.lib.subsystems.util.SubsystemUnit;
import first.lib.subsystems.util.TalonFXMotorType;
import org.wpilib.math.util.Units;

public class EndEffectorConstants {
  public static final GenericSubsystemWithCanCoderConfig kEndEffectorConfig = new GenericSubsystemWithCanCoderConfig();
  private static final GenericMotorConfig kEndEffectorMotorConfig = kEndEffectorConfig.addMotorConfig();
  public static final GenericSubsystemWithCanRangesConfig kClawConfig = new GenericSubsystemWithCanRangesConfig();
  private static final GenericMotorConfig kClawMotorConfig = kClawConfig.addMotorConfig();
  public static final CanRangeConfig kFirstCoralCanrangeConfig = kClawConfig.addCanRangeConfig(); // canRange 0
  public static final CanRangeConfig kSecondCoralCanrangeConfig = kClawConfig.addCanRangeConfig(); // canRange 1

  public static final int pivotID = 50;
  public static final int rollerID = 51;
  public static final int FIRST_CORAL_CANRANGE_ID = 52;
  public static final int SECOND_CORAL_CANRANGE_ID = 53;
  public static final int PIVOT_CANCODER_ID = 54;

  public static final double ROLLER_MOI = 0.001;

  public static final double Tunable_PIVOT_kP = 60;
  public static final double Tunable_PIVOT_kI = 0;
  public static final double Tunable_PIVOT_kD = 3.5;
  public static final double Tunable_PIVOT_kG = 0.9;
  public static final double Tunable_PIVOT_kS = 0.35;
  public static final double Tunable_PIVOT_kA = 0.19;
  public static final double Tunable_PIVOT_kV = 5;

  public static final double Tunable_PIVOT_Velo = 1000;
  public static final double Tunable_PIVOT_Accel = 9;
  public static final double Tunable_PIVOT_Jerk = 1000;

  public static final double PIVOT_CURRENT_LIMIT_AMPS = 40;

  public static final double ROLLER_CURRENT_LIMIT_AMPS = 40;

  public static final double ALGAE_GEAR_RATIO = 1.0 / 12.22;
  public static final double CORAL_GEAR_RATIO = 1.0 / 6.11;
  // No mechanism ratio on the claw Talon: it reports rotor rotations; the subsystem works in coral-roller radians.
  public static final double CLAW_RADIANS_PER_ROTOR_ROTATION = Units.rotationsToRadians(CORAL_GEAR_RATIO);

  public static final double PIVOT_RTS = 10;
  public static final double PIVOT_STM = 4;
  // The Talon reports pivot rotations (RotorToSensor x SensorToMechanism below); the subsystem works in radians.
  public static final double PIVOT_RADIANS_PER_TALON_ROTATION = Units.rotationsToRadians(1);

  public static final double ROLLER_STALLED_CURRENT = 40;
  // 10 rotor rev/s, in coral-roller radians per second
  public static final double ROLLER_STALLED_RAD_PER_SEC = 10 * CLAW_RADIANS_PER_ROTOR_ROTATION;

  public static final double CLAW_HOLD_ALGAE_AMPS = 70.0;
  public static final double PIVOT_TOLERANCE_RADIANS = Units.degreesToRadians(2.5);

  // ========End Effector Constant Positions========
  // Standardized angle constants with RADIAN suffix
  public static final double MAX_ANGLE_RADIANS = Units.degreesToRadians(119.8473749);
  public static final double MIN_ANGLE_RADIANS = Units.degreesToRadians(-92.16);
  public static final double MAX_SAFE_ANGLE_RADIANS = Units.rotationsToRadians(.155); // old value 53.9126895
  public static final double MIN_SAFE_ANGLE_RADIANS = Units.rotationsToRadians(-.169); // old value -61.1115004
  public static final double L3_FADEAWAY_ANGLE_RADIANS = Units.degreesToRadians(17.7998883 + 5);

  // Pivot positions in rotations
  public static final double IDLE_ANGLE_RADIANS = MIN_ANGLE_RADIANS;
  public static final double ALGAE_GROUND_ANGLE_RADIANS = Units.rotationsToRadians(-0.121337890625 - 0.01);
  public static final double ALGAE_IDLE_ANGLE_RADIANS = Units.degreesToRadians(-38.3080987);
  public static final double PROCESSOR_ANGLE_RADIANS = Units.rotationsToRadians(-0.033447265625);
  public static final double L1_FADEAWAY_ANGLE_RADIANS = Units.rotationsToRadians(-.21);
  public static final double L2_AGAINST_REEF_ANGLE_RADIANS = MAX_SAFE_ANGLE_RADIANS - Units.degreesToRadians(7);
  public static final double L3_AGAINST_REEF_ANGLE_RADIANS = Units.degreesToRadians(17.7998883); // Units.degreesToRadians(-16.3769186);
  public static final double L2_L3_AWAY_FROM_REEF_ANGLE_RADIANS = Units.degreesToRadians(17.7998883);
  public static final double L4_AGAINST_REEF_ANGLE_RADIANS = Units.degreesToRadians(2);
  public static final double L4_AWAY_FROM_REEF_ANGLE_RADIANS = L4_AGAINST_REEF_ANGLE_RADIANS;
  public static final double ALGAE_REMOVAL_ANGLE_RADIANS = Units.degreesToRadians(-56.8542103);
  public static final double BARGE_FORWARD_ANGLE_RADIANS = Units.degreesToRadians(43.8547133);
  public static final double BARGE_BACKWARD_ANGLE_RADIANS = MAX_ANGLE_RADIANS;
  public static final double PIVOT_ABSOLUTE_ENCODER_OFFSET = Units.rotationsToRadians(0.305908);
  public static final double PIVOT_CLIMB_SAFE_RADIANS = Units.rotationsToRadians(-.185); // Units.degreesToRadians(-82.8);

  public static final TalonFXConfiguration PIVOT_TALON_CONFIG = new TalonFXConfiguration()
      .withSlot0(
          new Slot0Configs()
              .withKP(Tunable_PIVOT_kP)
              .withKI(Tunable_PIVOT_kI)
              .withKD(Tunable_PIVOT_kD)
              .withKG(Tunable_PIVOT_kG)
              .withKA(Tunable_PIVOT_kA)
              .withKV(Tunable_PIVOT_kV)
              .withGravityType(GravityTypeValue.Arm_Cosine))
      .withSlot1(
          new Slot1Configs()
              .withKP(Tunable_PIVOT_kP * 4)
              .withKI(Tunable_PIVOT_kI)
              .withKD(Tunable_PIVOT_kD)
              .withKG(Tunable_PIVOT_kG)
              .withKA(Tunable_PIVOT_kA)
              .withKV(Tunable_PIVOT_kV)
              .withGravityType(GravityTypeValue.Arm_Cosine))
      .withMotionMagic(
          new MotionMagicConfigs()
              .withMotionMagicCruiseVelocity(Tunable_PIVOT_Velo)
              .withMotionMagicAcceleration(Tunable_PIVOT_Accel)
              .withMotionMagicJerk(Tunable_PIVOT_Jerk))
      .withMotorOutput(
          new MotorOutputConfigs()
              .withInverted(InvertedValue.Clockwise_Positive)
              .withNeutralMode(NeutralModeValue.Brake))
      .withFeedback(
          new FeedbackConfigs()
              .withRotorToSensorRatio(PIVOT_RTS)
              .withFeedbackRemoteSensorID(PIVOT_CANCODER_ID)
              .withSensorToMechanismRatio(PIVOT_STM)
              .withFeedbackSensorSource(FeedbackSensorSourceValue.RemoteCANcoder))
      .withCurrentLimits(
          new CurrentLimitsConfigs()
              .withSupplyCurrentLimitEnable(true)
              .withSupplyCurrentLimit(PIVOT_CURRENT_LIMIT_AMPS));

  public static final CANcoderConfiguration PIVOT_CANCODER_CONFIG = new CANcoderConfiguration()
      .withMagnetSensor(
          new MagnetSensorConfigs()
              .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive)
              .withAbsoluteSensorDiscontinuityPoint(0.5));

  public static final TalonFXConfiguration ROLLER_TALON_CONFIG = new TalonFXConfiguration()
      .withMotorOutput(
          new MotorOutputConfigs()
              .withInverted(InvertedValue.Clockwise_Positive)
              .withNeutralMode(NeutralModeValue.Brake))
      .withCurrentLimits(
          new CurrentLimitsConfigs()
              .withSupplyCurrentLimitEnable(true)
              .withSupplyCurrentLimit(ROLLER_CURRENT_LIMIT_AMPS));

  public static final CANrangeConfiguration CANRANGE_CONFIG = new CANrangeConfiguration()
      .withFovParams(new FovParamsConfigs().withFOVRangeX(12.75).withFOVRangeY(12.75))
      .withProximityParams(
          new ProximityParamsConfigs()
              .withMinSignalStrengthForValidMeasurement(40000)
              .withProximityThreshold(Units.inchesToMeters(3))
              .withProximityHysteresis(0.006));

  public enum ClawState {
    NONE, IDLE, INTAKING_CORAL, HOLDING_CORAL, SCORING, SCORING_L1, SCORING_ALGAE, ALGAE
  }

  // Roller Voltages
  public static final double ROLLER_INTAKE_CORAL_VOLTS = 7;
  public static final double ROLLER_SCORING_VOLTS = -12;
  public static final double ROLLER_SCORING_L1_VOLTS = 6;
  public static final double ROLLER_SCORING_ALGAE_VOLTS = -5;
  public static final double ROLLER_HOLDING_CORAL_VOLTS = 3;

  // Reef Collision Avoidance
  public static final double FULLY_EXTENDED_DISTANCE_METERS = Units.inchesToMeters(
      36); // distance from the center of the robot to the end of the end effector
  public static final double END_EFFECTOR_POLES_CLEARANCE_METERS = Units.inchesToMeters(6);

  static {
    kEndEffectorConfig.name = "End Effector";
    kEndEffectorConfig.unit = SubsystemUnit.RADIANS;
    kEndEffectorConfig.unitToRotorRatio = PIVOT_RADIANS_PER_TALON_ROTATION;
    kEndEffectorConfig.momentOfInertia = 0.01;
    kEndEffectorConfig.canCoderConfig.CANID = new CANDeviceId(PIVOT_CANCODER_ID, CANBusId.MISC);
    kEndEffectorConfig.canCoderConfig.config = PIVOT_CANCODER_CONFIG;
    kEndEffectorConfig.cancoderToUnitsRatio = Units.rotationsToRadians(1) / PIVOT_STM; // CANcoder is before the STM
                                                                                       // stage
    // Sim plant: pivot rotations per rotor rotation, and per CANcoder rotation (RotorToSensor x SensorToMechanism).
    kEndEffectorConfig.ratioForSim = 1.0 / (PIVOT_RTS * PIVOT_STM);
    kEndEffectorConfig.cancoderUnitsForSim = 1.0 / PIVOT_STM;
    // Sim hard stops: stowed (hanging) and the far end of travel.
    kEndEffectorConfig.simHardStopMinUnits = MIN_ANGLE_RADIANS;
    kEndEffectorConfig.simHardStopMaxUnits = MAX_ANGLE_RADIANS;
    kEndEffectorMotorConfig.name = "End Effector";
    kEndEffectorMotorConfig.talonCANID = new CANDeviceId(pivotID, CANBusId.MISC);
    kEndEffectorMotorConfig.fxConfig = PIVOT_TALON_CONFIG;
    kEndEffectorMotorConfig.motorType = TalonFXMotorType.KRAKEN_X60_FOC;

    kClawConfig.name = "Claw";
    kClawConfig.unit = SubsystemUnit.RADIANS;
    kClawConfig.unitToRotorRatio = CLAW_RADIANS_PER_ROTOR_ROTATION;
    kClawConfig.momentOfInertia = ROLLER_MOI;
    kClawMotorConfig.name = "Claw";
    kClawMotorConfig.talonCANID = new CANDeviceId(rollerID, CANBusId.MISC);
    kClawMotorConfig.fxConfig = ROLLER_TALON_CONFIG;
    kClawMotorConfig.motorType = TalonFXMotorType.KRAKEN_X60_FOC;

    kFirstCoralCanrangeConfig.name = "First Coral Canrange";
    kFirstCoralCanrangeConfig.CANID = new CANDeviceId(FIRST_CORAL_CANRANGE_ID, CANBusId.MISC);
    kFirstCoralCanrangeConfig.config = CANRANGE_CONFIG;
    kSecondCoralCanrangeConfig.name = "Second Coral Canrange";
    kSecondCoralCanrangeConfig.CANID = new CANDeviceId(SECOND_CORAL_CANRANGE_ID, CANBusId.MISC);
    kSecondCoralCanrangeConfig.config = CANRANGE_CONFIG;
  }

}
