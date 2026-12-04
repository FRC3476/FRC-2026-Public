package first.config;

import java.util.EnumSet;
import java.util.Set;

import first.lib.subsystems.util.CANBusId;
import first.lib.util.Util;

/**
 * Which subsystems are enabled, and the CAN buses they are on. Change ConfigConstants.ROBOT_CONFIG to switch between
 * configurations. A disabled subsystem is still constructed, with disabled IO.
 */
public enum RobotConfig {
  /** Godzilla with every subsystem enabled. */
  GODZILLA(EnumSet.allOf(Subsystem.class)),

  /** All subsystems disabled. */
  ALL_DISABLED(EnumSet.noneOf(Subsystem.class)),

  /** Drivetrain only - for drive testing and tuning. */
  DRIVE_ONLY(EnumSet.of(Subsystem.DRIVE));

  /** Enum of all subsystems that can be enabled/disabled. */
  public enum Subsystem {
    DRIVE, VISION, INTAKE_ROLLER, INTAKE_PIVOT, FEEDER, ELEVATOR, END_EFFECTOR, CLAW, CLIMBER, CLIMB_ROLLER, LED
  }

  private final Set<Subsystem> enabledSubsystems;
  private final int[] disabledCANIds;

  RobotConfig(Set<Subsystem> enabledSubsystems) {
    this(enabledSubsystems, new int[] {});
  }

  RobotConfig(Set<Subsystem> enabledSubsystems, int[] disabledCANIds) {
    this.enabledSubsystems = enabledSubsystems;
    this.disabledCANIds = disabledCANIds;
  }

  public boolean isEnabled(Subsystem subsystem) {
    return enabledSubsystems.contains(subsystem) && ConfigConstants.currentMode != ConfigConstants.Mode.REPLAY;
  }

  public boolean isDisabled(Subsystem subsystem) {
    return !isEnabled(subsystem);
  }

  public boolean isCANIDDisabled(int canId) {
    return Util.isValueInArray(canId, disabledCANIds);
  }

  public Set<Subsystem> getEnabledSubsystems() {
    return EnumSet.copyOf(enabledSubsystems);
  }

  public CANBusId driveCANBus() {
    return CANBusId.DRIVE;
  }

  public CANBusId miscCANBus() {
    return CANBusId.MISC;
  }

  public CANBusId rioCANBus() {
    return CANBusId.RIO;
  }
}
