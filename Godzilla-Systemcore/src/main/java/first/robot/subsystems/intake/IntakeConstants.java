package first.robot.subsystems.intake;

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

public class IntakeConstants {

  public static final GenericSubsystemWithCanCoderConfig kIntakePivotConfig = new GenericSubsystemWithCanCoderConfig();
  private static final GenericMotorConfig kIntakePivotMotorConfig = kIntakePivotConfig.addMotorConfig();
  public static final GenericSubsystemWithCanRangesConfig kIntakeRollerConfig = new GenericSubsystemWithCanRangesConfig();
  private static final GenericMotorConfig kIntakeRollerMotorConfig = kIntakeRollerConfig.addMotorConfig();
  public static final CanRangeConfig kIntakeCanRangeConfig = kIntakeRollerConfig.addCanRangeConfig();
  // Motor IDs
  public static final int intakePivotID = 30;
  public static final int intakeRollerID = 31;
  public static final int intakelvl1BlockerID = 32;
  // Sensor IDs
  public static final int CANCODER_ID = 33;
  public static final int CANRANGE_ID = 34;

  // Setpoints
  public static final double PIVOT_TOLERANCE_RADIANS = Units.degreesToRadians(1.5);

  // Pivot positions, in pivot radians with 0 where the pivot's COM is level with its axis (from the CAD).
  // Hard stops from the CAD B-rep, swept about the joint axis: 25C-INT-P023 meets 25C-INT-P016#3 going down (the
  // bumper)
  // and 25C-INT-P016#2 going up. The setpoints sit 2 deg inside them.
  public static final double PIVOT_DOWN_HARD_STOP_POSITION = Units.degreesToRadians(-28.227);
  public static final double PIVOT_UP_HARD_STOP_POSITION = Units.degreesToRadians(103.863);
  public static final double PIVOT_INTAKE_POSITION = PIVOT_DOWN_HARD_STOP_POSITION + Units.degreesToRadians(2); // down
  public static final double PIVOT_UP_POSITION = PIVOT_UP_HARD_STOP_POSITION - Units.degreesToRadians(2); // stowed
  // L1 scoring: 65.787 deg before PIVOT_STM was fixed; real = 0.8889 * old + 7.33 deg (old -40 deg was the down stop).
  public static final double PIVOT_SCORING_POSITION = Units.degreesToRadians(65.807);

  // L1 Blocker Positions
  public static final double L1_BLOCKER_ENGAGED_POSITION = -0.44;
  public static final double L1_BLOCKER_DISENGAGED_POSITION = 0.0;
  public static final double L1_BLOCKER_ENGAGED_STALL_VOLTAGE = -4;
  public static final double L1_BLOCKER_DISENGAGED_STALL_VOLTAGE = 1;
  public static final double L1_BLOCKER_TORQUE_ENGAGE_AMPS = -20;
  public static final double L1_BLOCKER_TORQUE_DISENGAGE_AMPS = 10;

  // Roller Voltages
  public static final double ROLLER_SCORING_OUT_VOLTS = -6.0;

  public enum IntakeState {
    NONE, STOW, INTAKE, REJECT_CORAL, REJECT_INTAKE_CORAL, REJECT_INTAKE_CORAL_STAGED, REJECT_INTAKE_CORAL_HANDOFF, IDLE, HAND_OFF, SCORING, SCORING_PREP, JAM_DETECTED
  }

  // Gear ratios
  public static final double PIVOT_RTS = 16.0 * 12.0 / 10.0; // X44- (pivot slap down): (61.71 : 1)
  public static final double PIVOT_STM = 54.0 / 12.0;
  // PIVOT_STM was 54 / 12 = 4 (integer division) until 2026-11-22, so the gains and motion limits below were tuned in
  // units 4.5 / 4 times a real pivot rotation. They're converted with this factor to keep the tuned behavior.
  private static final double PRE_FIX_ROTATIONS_PER_ROTATION = 4.5 / 4.0;
  // The Talon reports pivot rotations (RotorToSensor x SensorToMechanism above); the subsystem works in radians.
  public static final double PIVOT_RADIANS_PER_TALON_ROTATION = Units.rotationsToRadians(1);

  public static final double L1_BAR_GEAR_RATIO = 1.0 / 3.0; // X44- L1 bar: (1:3)
  public static final double ROLLER_GEAR_RATIO = 1.0 / 5.56; // X44- Rollers: (5.56 : 1)
  // No mechanism ratio on the roller Talon: it reports rotor rotations; the subsystem works in roller radians.
  public static final double ROLLER_RADIANS_PER_ROTOR_ROTATION = Units.rotationsToRadians(ROLLER_GEAR_RATIO);

  // MOI
  public static final double PIVOT_MOI = 0.01;
  public static final double L1_BAR_MOI = 0.01;
  public static final double ROLLER_MOI = 0.001;

  // Current limits
  // Roller, L1, Pivot
  // public static final double MAX_SUPPLY_CURRENT_LIMIT = 50.0; // Amps
  public static final double ROLLER_MAX_SUPPLY_CURRENT_LIMIT = 40.0; // Amps
  public static final double L1_MAX_SUPPLY_CURRENT_LIMIT = 40.0; // Amps
  public static final double PIVOT_MAX_SUPPLY_CURRENT_LIMIT = 40.0; // Amps

  // public static final double ROLLER_MAX_SUPPLY_CURRENT_LIMIT = 40.0; // Amps
  // public static final double L1_MAX_SUPPLY_CURRENT_LIMIT = 40.0; // Amps
  // public static final double PIVOT_MAX_SUPPLY_CURRENT_LIMIT = 40.0; // Amps

  // PID constants
  public static final double Tuneable_pivotKP = 50 * PRE_FIX_ROTATIONS_PER_ROTATION; // 50 V per pre-fix rotation
  public static final double Tuneable_pivotKI = 0.0; // Integral gain
  public static final double Tuneable_pivotKD = 0.0; // Derivative gain
  public static final double Tuneable_pivotKG = 0.425; // Gravity feedforward
  public static final double Tuneable_pivotKS = 0.125; // Gravity feedforward

  // Motion constraints
  // Pivot rotations per second (and s^2, s^3); 1000, 50 and 1000 in pre-fix units.
  public static final double Tuneable_pivot_ACCEL = 1000 / PRE_FIX_ROTATIONS_PER_ROTATION;
  public static final double Tuneable_pivot_VELOCITY = 50 / PRE_FIX_ROTATIONS_PER_ROTATION;
  public static final double Tuneable_pivotJERK = 1000 / PRE_FIX_ROTATIONS_PER_ROTATION;

  // PID constants
  public static final double lvl1blockerKG = 0.0; // Gravity feedforward
  public static final double lvl1blockerKP = 80.0; // Proportional gain
  public static final double lvl1blockerKI = 0.0; // Integral gain
  public static final double lvl1blockerKD = 0.0; // Derivative gain

  // Motion constraints
  public static final double lvl1blockerMAX_ACCEL = 1000; // rad/s^2
  public static final double lvl1blockerMAX_VELOCITY = 50; // rad/s
  public static final double lvl1blockerJERK = 1000; // rad/s^3

  public static final double L1_BLOCKER_CORAL_ENGAGED_POSITION = 0.0; // radians
  public static final double L1_BLOCKER_CORAL_DISENGAGED_POSITION = 0.0; // radians

  // Stall detection
  public static final double ROLLER_STALLED_CURRENT_A = 1000;
  public static final double ROLLER_STALLED_RPS = 0;
  public static final double DEJAM_DEBOUNCE_SECONDS = 0.1;

  public static final TalonFXConfiguration PIVOT_TALON_CONFIG = new TalonFXConfiguration()
      .withSlot0(
          new Slot0Configs()
              .withKP(Tuneable_pivotKP)
              .withKI(Tuneable_pivotKI)
              .withKD(Tuneable_pivotKD)
              .withKG(Tuneable_pivotKG)
              .withGravityType(GravityTypeValue.Arm_Cosine))
      .withMotionMagic(
          new MotionMagicConfigs()
              .withMotionMagicCruiseVelocity(Tuneable_pivot_VELOCITY)
              .withMotionMagicAcceleration(Tuneable_pivot_ACCEL)
              .withMotionMagicJerk(Tuneable_pivotJERK))
      .withMotorOutput(
          new MotorOutputConfigs()
              .withInverted(InvertedValue.Clockwise_Positive)
              .withNeutralMode(NeutralModeValue.Brake))
      .withFeedback(
          new FeedbackConfigs()
              .withRotorToSensorRatio(PIVOT_RTS)
              .withFeedbackRemoteSensorID(CANCODER_ID)
              .withSensorToMechanismRatio(PIVOT_STM)
              .withFeedbackSensorSource(FeedbackSensorSourceValue.RemoteCANcoder))
      .withCurrentLimits(
          new CurrentLimitsConfigs()
              .withSupplyCurrentLimitEnable(true)
              .withSupplyCurrentLimit(PIVOT_MAX_SUPPLY_CURRENT_LIMIT));

  public static final CANcoderConfiguration CANCODER_CONFIG = new CANcoderConfiguration()
      .withMagnetSensor(
          new MagnetSensorConfigs()
              .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive)
              .withAbsoluteSensorDiscontinuityPoint(0.5));

  public static final TalonFXConfiguration L1Bar_TALON_CONFIG = new TalonFXConfiguration()
      .withSlot0(
          new Slot0Configs()
              .withKP(lvl1blockerKP)
              .withKI(lvl1blockerKI)
              .withKD(lvl1blockerKD)
              .withKG(lvl1blockerKG)
              .withGravityType(GravityTypeValue.Arm_Cosine))
      .withMotionMagic(
          new MotionMagicConfigs()
              .withMotionMagicCruiseVelocity(lvl1blockerMAX_VELOCITY)
              .withMotionMagicAcceleration(lvl1blockerMAX_ACCEL)
              .withMotionMagicJerk(lvl1blockerJERK))
      .withMotorOutput(
          new MotorOutputConfigs()
              .withInverted(InvertedValue.CounterClockwise_Positive)
              .withNeutralMode(NeutralModeValue.Brake))
      .withCurrentLimits(
          new CurrentLimitsConfigs()
              .withSupplyCurrentLimitEnable(true)
              .withSupplyCurrentLimit(L1_MAX_SUPPLY_CURRENT_LIMIT));

  public static final TalonFXConfiguration ROLLER_TALON_CONFIG = new TalonFXConfiguration()
      .withMotorOutput(
          new MotorOutputConfigs()
              .withInverted(InvertedValue.CounterClockwise_Positive)
              .withNeutralMode(NeutralModeValue.Brake))
      .withCurrentLimits(
          new CurrentLimitsConfigs()
              .withSupplyCurrentLimitEnable(true)
              .withSupplyCurrentLimit(PIVOT_MAX_SUPPLY_CURRENT_LIMIT));

  public static final CANrangeConfiguration CANRANGE_CONFIG = new CANrangeConfiguration()
      .withFovParams(new FovParamsConfigs().withFOVRangeX(7).withFOVRangeY(7))
      .withProximityParams(
          new ProximityParamsConfigs()
              .withMinSignalStrengthForValidMeasurement(8000)
              .withProximityThreshold(0.53)
              .withProximityHysteresis(0.01));

  static {
    kIntakePivotConfig.name = "Intake Pivot";
    kIntakePivotConfig.unit = SubsystemUnit.RADIANS;
    kIntakePivotConfig.unitToRotorRatio = PIVOT_RADIANS_PER_TALON_ROTATION;
    kIntakePivotConfig.momentOfInertia = PIVOT_MOI;
    kIntakePivotConfig.canCoderConfig.CANID = new CANDeviceId(CANCODER_ID, CANBusId.MISC);
    kIntakePivotConfig.canCoderConfig.config = CANCODER_CONFIG;
    kIntakePivotConfig.cancoderToUnitsRatio = Units.rotationsToRadians(1) / PIVOT_STM; // CANcoder is before the STM
                                                                                       // stage
    // Sim plant: pivot rotations per rotor rotation, and per CANcoder rotation (RotorToSensor x SensorToMechanism).
    kIntakePivotConfig.ratioForSim = 1.0 / (PIVOT_RTS * PIVOT_STM);
    kIntakePivotConfig.cancoderUnitsForSim = 1.0 / PIVOT_STM;
    // Sim hard stops: the CAD stops (the bumper and stow).
    kIntakePivotConfig.simHardStopMinUnits = PIVOT_DOWN_HARD_STOP_POSITION;
    kIntakePivotConfig.simHardStopMaxUnits = PIVOT_UP_HARD_STOP_POSITION;
    kIntakePivotMotorConfig.name = "Intake Pivot";
    kIntakePivotMotorConfig.talonCANID = new CANDeviceId(intakePivotID, CANBusId.MISC);
    kIntakePivotMotorConfig.fxConfig = PIVOT_TALON_CONFIG;
    kIntakePivotMotorConfig.motorType = TalonFXMotorType.KRAKEN_X60_FOC;

    kIntakeRollerConfig.name = "Intake Roller";
    kIntakeRollerConfig.unit = SubsystemUnit.RADIANS;
    kIntakeRollerConfig.unitToRotorRatio = ROLLER_RADIANS_PER_ROTOR_ROTATION;
    kIntakeRollerConfig.momentOfInertia = ROLLER_MOI;
    kIntakeRollerMotorConfig.name = "Intake Roller";
    kIntakeRollerMotorConfig.talonCANID = new CANDeviceId(intakeRollerID, CANBusId.MISC);
    kIntakeRollerMotorConfig.fxConfig = ROLLER_TALON_CONFIG;
    kIntakeRollerMotorConfig.motorType = TalonFXMotorType.KRAKEN_X60_FOC;

    kIntakeCanRangeConfig.name = "Intake CanRange";
    kIntakeCanRangeConfig.config = CANRANGE_CONFIG;
    kIntakeCanRangeConfig.CANID = new CANDeviceId(CANRANGE_ID, CANBusId.MISC);
  }

}
