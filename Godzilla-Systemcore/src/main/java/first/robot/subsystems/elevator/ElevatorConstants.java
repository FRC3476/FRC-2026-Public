package first.robot.subsystems.elevator;

import first.robot.generated.GodzillaMassModel;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import first.lib.subsystems.config.GenericSubsystemConfig;
import first.lib.subsystems.config.GenericSubsystemConfig.FollowMode;
import first.lib.subsystems.config.GenericSubsystemConfig.GenericMotorConfig;
import first.lib.subsystems.util.CANBusId;
import first.lib.subsystems.util.CANDeviceId;
import first.lib.subsystems.util.SubsystemUnit;
import first.lib.subsystems.util.TalonFXMotorType;
import first.lib.util.CTREUtil;
import org.wpilib.math.util.Units;

public class ElevatorConstants {

  // Right (40) leads; left (41) follows it, opposed.
  public static final GenericSubsystemConfig kElevatorConfig = new GenericSubsystemConfig();
  private static final GenericMotorConfig kElevatorRightConfig = kElevatorConfig.addLeadMotorConfig();
  private static final GenericMotorConfig kElevatorLeftConfig = kElevatorConfig.addMotorConfig();

  public static final int elevatorRightID = 40;
  public static final int elevatorLeftID = 41;
  public static final int elevatorExtraID = 42;

  // Talon units are meters (SensorToMechanismRatio below); gains and MotionMagic are the 2025 per-inch values in meters
  public static final double Tunable_ELEVATOR_kP = 2 / Units.inchesToMeters(1); // 2 V/in
  public static final double Tunable_ELEVATOR_kI = 0;
  public static final double Tunable_ELEVATOR_kD = 0.1 / Units.inchesToMeters(1); // 0.1 V/(in/s)
  public static final double Tunable_ELEVATOR_kG = 0.04;
  public static final double Tunable_ELEVATOR_kS = 0.2;

  public static final double Tunable_ELEVATOR_Velo = Units.inchesToMeters(300); // 300 in/s
  public static final double Tunable_ELEVATOR_Accel = Units.inchesToMeters(3000); // 3000 in/s^2
  public static final double Tunable_ELEVATOR_Jerk = Units.inchesToMeters(10000); // 10000 in/s^3

  public static final double ELEVATOR_CURRENT_LIMIT_AMPS = 80;

  public static final double DRUM_RADIUS_METERS = Units.inchesToMeters(1.128); // Radius of drum/pulley
  public static final double kGearing = (1.0 / 5.0); // Motor to drum gearing
  // The Talons' SensorToMechanismRatio (below) already converts rotor rotations to meters of travel, so the subsystem's
  // units are the Talon's units.
  public static final double kElevatorUnitToRotorRatio = 1.0; // Ratio between elevator units (here, meters for sim bot)
                                                              // to motor rotations

  public static final double CARRIAGE_MASS_KG = 1.97312681; // Mass of elevator carriage

  public static final double ELEVATOR_SETPOINT_TOLERANCE_METER = Units.inchesToMeters(0.5);

  public static final double ELEVATOR_MOTOR_TO_SENSOR_RATIO = 1
      / (kGearing
          * 2.0
          * DRUM_RADIUS_METERS
          * Math.PI); // Ratio between elevator units (here, inches for real bot) to motor
  // rotations

  public static final double STALLED_CURRENT = 40;
  public static final double STALLED_METERS_PER_SEC = Units.inchesToMeters(2.0);
  // Above this elevator speed the end effector moves on slot 1 (4x kP)
  public static final double END_EFFECTOR_SLOT1_ELEVATOR_SPEED_METERS_PER_SEC = Units.inchesToMeters(10);
  public static final double STALLED_TOLERANCE_METERS = Units.inchesToMeters(2.0);
  public static final double DEJAM_DISTANCE_METERS = Units.inchesToMeters(12.0);
  public static final double DEJAM_DEBOUNCE_SECONDS = 0.1;

  public static final TalonFXConfiguration elevatorRightTalon = new TalonFXConfiguration()
      .withSlot0(
          new Slot0Configs()
              .withKP(Tunable_ELEVATOR_kP)
              .withKI(Tunable_ELEVATOR_kI)
              .withKD(Tunable_ELEVATOR_kD)
              .withKG(Tunable_ELEVATOR_kG)
              .withGravityType(GravityTypeValue.Elevator_Static))
      .withFeedback(
          new FeedbackConfigs()
              .withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor)
              .withSensorToMechanismRatio(ELEVATOR_MOTOR_TO_SENSOR_RATIO))
      .withMotionMagic(
          new MotionMagicConfigs()
              .withMotionMagicCruiseVelocity(Tunable_ELEVATOR_Velo)
              .withMotionMagicAcceleration(Tunable_ELEVATOR_Accel)
              .withMotionMagicJerk(Tunable_ELEVATOR_Jerk))
      .withMotorOutput(
          new MotorOutputConfigs()
              .withInverted(InvertedValue.CounterClockwise_Positive)
              .withNeutralMode(NeutralModeValue.Brake))
      .withCurrentLimits(
          new CurrentLimitsConfigs()
              .withSupplyCurrentLimitEnable(true)
              .withSupplyCurrentLimit(ELEVATOR_CURRENT_LIMIT_AMPS));

  // ========Elevator Constant Positions========
  public static final double ELEVATOR_ZERO_SETPOINT_METER = Units.inchesToMeters(0.0);
  public static final double ELEVATOR_MAX_SETPOINT_METER = Units.inchesToMeters(55.5); // max height

  // Homing sequence constants
  public static final double ELEVATOR_HOMING_VOLTAGE = -1; // Downward voltage for homing
  public static final double HOMING_TIMEOUT_SECONDS = 6.0; // Max time to allow for homing

  // Coral scoring heights
  public static final double ELEVATOR_L2_AGAINST_REEF_SETPOINT_METER = 0; // 8.675; // 14.418111 + 2;
  public static final double ELEVATOR_L2_AWAY_FROM_REEF_SETPOINT_METER = Units.inchesToMeters(7.078988 + 1);
  public static final double ELEVATOR_L1_AGAINST_REEF_FADEAWAY_SETPOINT_METER = Units.inchesToMeters(5);
  public static final double ELEVATOR_L2_AGAINST_REEF_FADEAWAY_SETPOINT_METER = ELEVATOR_L2_AGAINST_REEF_SETPOINT_METER;
  public static final double ELEVATOR_L3_AGAINST_REEF_SETPOINT_METER = Units.inchesToMeters(24.79); // 30.029785 +
                                                                                                    // 2.5;
  public static final double ELEVATOR_L3_AWAY_FROM_REEF_SETPOINT_METER = Units.inchesToMeters(23.003301 + 1);
  public static final double ELEVATOR_L3_AGAINST_REEF_FADEAWAY_SETPOINT_METER = ELEVATOR_L3_AGAINST_REEF_SETPOINT_METER
      - Units.inchesToMeters(4);
  public static final double ELEVATOR_L4_AGAINST_REEF_SETPOINT_METER = ELEVATOR_MAX_SETPOINT_METER;
  public static final double ELEVATOR_L4_AWAY_FROM_REEF_SETPOINT_METER = ELEVATOR_MAX_SETPOINT_METER;
  public static final double ELEVATOR_L4_AGAINST_REEF_FADEAWAY_SETPOINT_METER = ELEVATOR_L4_AGAINST_REEF_SETPOINT_METER;

  // Algae scoring heights
  public static final double ELEVATOR_L2_ALGAE_AGAINST_REEF_SETPOINT_METER = Units.inchesToMeters(30.907161 - 1.5
      - 1.5);
  public static final double ELEVATOR_L3_ALGAE_AGAINST_REEF_SETPOINT_METER = Units.inchesToMeters(45.325558 - 1.5);

  // Barge heights
  public static final double ELEVATOR_BARGE_SETPOINT_METER = ELEVATOR_MAX_SETPOINT_METER;

  public static final double MIN_HEIGHT_METERS = ELEVATOR_ZERO_SETPOINT_METER; // Minimum elevator height
  public static final double MAX_HEIGHT_METERS = ELEVATOR_MAX_SETPOINT_METER; // Maximum elevator height

  static {
    kElevatorConfig.name = "Elevator";
    kElevatorConfig.unit = SubsystemUnit.METERS;
    kElevatorConfig.unitToRotorRatio = kElevatorUnitToRotorRatio;
    // Sim only. The unit ratio is 1 (the Talon's SensorToMechanism converts to meters), so the sim plant's inertia sits
    // at the rotor: each of the two motors carries half the moving mass, reflected through meters per rotor radian.
    // Uses everything stage 2 carries (both stages and the end effector), the load at full height.
    kElevatorConfig.momentOfInertia = (GodzillaMassModel.ELEVATOR_STAGE_2_CARRIED_MASS_KG / 2.0)
        * Math.pow(1.0 / (ELEVATOR_MOTOR_TO_SENSOR_RATIO * 2.0 * Math.PI), 2);
    kElevatorConfig.followMode = FollowMode.FOLLOW;
    kElevatorConfig.simHardStopMinUnits = ELEVATOR_ZERO_SETPOINT_METER; // sim hard stop: the bottom

    kElevatorRightConfig.name = "Elevator Right";
    kElevatorRightConfig.talonCANID = new CANDeviceId(elevatorRightID, CANBusId.MISC);
    kElevatorRightConfig.fxConfig = elevatorRightTalon;
    kElevatorRightConfig.motorType = TalonFXMotorType.KRAKEN_X60_FOC;
    kElevatorLeftConfig.name = "Elevator Left";
    kElevatorLeftConfig.talonCANID = new CANDeviceId(elevatorLeftID, CANBusId.MISC);
    kElevatorLeftConfig.fxConfig = CTREUtil.invertedClone(elevatorRightTalon); // opposite inversion: follows opposed
    kElevatorLeftConfig.motorType = TalonFXMotorType.KRAKEN_X60_FOC;
  }

}
