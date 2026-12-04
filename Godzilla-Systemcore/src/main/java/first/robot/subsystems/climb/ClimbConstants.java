package first.robot.subsystems.climb;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import first.lib.subsystems.config.GenericSubsystemConfig;
import first.lib.subsystems.config.GenericSubsystemConfig.GenericMotorConfig;
import first.lib.subsystems.util.CANBusId;
import first.lib.subsystems.util.CANDeviceId;
import first.lib.subsystems.util.SubsystemUnit;
import first.lib.subsystems.util.TalonFXMotorType;
import org.wpilib.math.util.Units;

public class ClimbConstants {
  public static final GenericSubsystemConfig kClimbRollerConfig = new GenericSubsystemConfig();
  private static final GenericMotorConfig kClimbRollerMotorConfig = kClimbRollerConfig.addMotorConfig();
  public static final GenericSubsystemConfig kClimberConfig = new GenericSubsystemConfig();
  private static final GenericMotorConfig kClimberMotorConfig = kClimberConfig.addMotorConfig();
  public static final double reduction = (1 / 23.11);
  // No mechanism ratio on the climber Talon: it reports rotor rotations; the subsystem works in output radians.
  public static final double CLIMBER_RADIANS_PER_ROTOR_ROTATION = Units.rotationsToRadians(reduction);
  public static final double climbMOI = 0.01;

  public static final int ID = 60;
  public static final int rollerID = 61;

  public static final double ROLLER_MOI = 0.001;
  public static final double ROLLER_GEAR_RATIO = 4; // TODO : update with true value
  // No mechanism ratio on the roller Talon: it reports rotor rotations; the subsystem works in roller radians.
  public static final double ROLLER_RADIANS_PER_ROTOR_ROTATION = Units.rotationsToRadians(ROLLER_GEAR_RATIO);

  // Deploy / climb until 91 / 209 rotor rotations, in output radians
  public static final double CLIMB_DEPLOY_POSITION = 91 * CLIMBER_RADIANS_PER_ROTOR_ROTATION;
  public static final double CLIMB_CLIMB_POSITION = 209 * CLIMBER_RADIANS_PER_ROTOR_ROTATION;
  public static final double CLIMB_DEPLOY_VOLTAGE = 12;
  public static final double CLIMB_CLIMB_VOLTAGE = 12;
  public static final double STALL_AMPS = 1000.0;
  public static final double STALL_VELOCITY = 0.0;
  public static final double CLIMB_ANGLE_SNAP = 109.69;

  public static final double PIVOT_CURRENT_LIMIT_AMPS = 120;

  public static final TalonFXConfiguration CLIMB_TALON_CONFIG = new TalonFXConfiguration()
      .withMotorOutput(
          new MotorOutputConfigs()
              .withInverted(InvertedValue.Clockwise_Positive)
              .withNeutralMode(NeutralModeValue.Brake))
      .withCurrentLimits(
          new CurrentLimitsConfigs()
              .withSupplyCurrentLimitEnable(true)
              .withSupplyCurrentLimit(PIVOT_CURRENT_LIMIT_AMPS));

  public static final double ROLLER_HOLD_CAGE_AMPS = -60.0; // TODO fine-adjust
  public static final double ROLLER_BACKOUT_VOLTS = 0.5; // TODO fine-adjust
  public static final double ROLLER_CURRENT_LIMIT_AMPS = 80.0;
  // 10 rotor rev/s, in roller radians per second
  public static final double ROLLER_STALLED_RAD_PER_SEC = 10 * ROLLER_RADIANS_PER_ROTOR_ROTATION; // TODO fine-adjust
  public static final double ROLLER_STALLED_CURRENT = 40.0; // TODO fine-adjust

  public static final TalonFXConfiguration ROLLER_TALON_CONFIG = new TalonFXConfiguration()
      .withMotorOutput(
          new MotorOutputConfigs()
              .withInverted(InvertedValue.CounterClockwise_Positive)
              .withNeutralMode(NeutralModeValue.Brake))
      .withCurrentLimits(
          new CurrentLimitsConfigs()
              .withSupplyCurrentLimitEnable(true)
              .withSupplyCurrentLimit(ClimbConstants.ROLLER_CURRENT_LIMIT_AMPS));
  public static final int LIMIT_SWITCH_PIN = 9;
  public static final double CLIMB_LATCHED_RESET_SECONDS = 0.5;

  static {
    kClimbRollerConfig.name = "Climb Roller";
    kClimbRollerConfig.unit = SubsystemUnit.RADIANS;
    kClimbRollerConfig.unitToRotorRatio = ROLLER_RADIANS_PER_ROTOR_ROTATION;
    kClimbRollerConfig.momentOfInertia = ROLLER_MOI;
    kClimbRollerMotorConfig.name = "Climb Roller";
    kClimbRollerMotorConfig.talonCANID = new CANDeviceId(rollerID, CANBusId.MISC);
    kClimbRollerMotorConfig.fxConfig = ROLLER_TALON_CONFIG;
    kClimbRollerMotorConfig.motorType = TalonFXMotorType.KRAKEN_X60_FOC;

    kClimberConfig.name = "Climb";
    kClimberConfig.unit = SubsystemUnit.RADIANS;
    kClimberConfig.unitToRotorRatio = CLIMBER_RADIANS_PER_ROTOR_ROTATION;
    kClimberConfig.momentOfInertia = climbMOI;
    kClimberMotorConfig.name = "Climb";
    kClimberMotorConfig.talonCANID = new CANDeviceId(ID, CANBusId.MISC);
    kClimberMotorConfig.fxConfig = CLIMB_TALON_CONFIG;
    kClimberMotorConfig.motorType = TalonFXMotorType.KRAKEN_X60_FOC;
  }

}
