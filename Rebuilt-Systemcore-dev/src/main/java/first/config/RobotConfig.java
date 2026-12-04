package first.config;

import java.util.EnumSet;
import java.util.Set;

import first.lib.subsystems.util.CANBusId;
import first.lib.util.Util;

/**
 * Robot configuration enum that defines which subsystems are enabled for different prototype configurations. Change
 * Constants.ROBOT_CONFIG to switch between configurations.
 */
public enum RobotConfig {
  // TODO: update the possible configs

  /** Full competition robot with all subsystems enabled. */
  FULL_ROBOT1(EnumSet.allOf(Subsystem.class)),

  FULL_ROBOT2(EnumSet.complementOf(EnumSet.of(Subsystem.LED))), // ROBOT2 doesn't have LEDs

  /** SANDSPIT2 */
  SANDSPIT2(EnumSet.of(Subsystem.DRIVE, Subsystem.SHOOTER, Subsystem.HOOD, Subsystem.FEEDER, Subsystem.HOPPER,
      Subsystem.INTAKE_ROLLER, Subsystem.INTAKE_PIVOT, Subsystem.BOX, Subsystem.VISION_APRILTAG)),

  /** All subsystems disabled. */
  ALL_DISABLED(EnumSet.noneOf(Subsystem.class)),

  DRIVE_ONLY(EnumSet.of(Subsystem.DRIVE)),

  /** Drivetrain only - for drive testing and tuning. */
  DRIVETRAIN_AND_VISION_ONLY(EnumSet.of(Subsystem.DRIVE, Subsystem.VISION_APRILTAG)),

  /** Intake prototype - drivetrain + intake roller only. */
  INTAKE_PROTOTYPE(EnumSet.of(Subsystem.DRIVE, Subsystem.INTAKE_ROLLER)),;

  /** Enum of all subsystems that can be enabled/disabled. */
  public enum Subsystem {
    DRIVE, VISION_APRILTAG, VISION_OBJECTDETECTION, VISION_HOPPERDETECTION, SHOOTER, HOOD, FEEDER, HOPPER, INTAKE_ROLLER, INTAKE_PIVOT, BOX, LED
  }

  private final Set<Subsystem> enabledSubsystems;
  private final CANBusId driveCANBus;
  private final CANBusId s0CANBus;
  private final CANBusId s1CANBus;
  private final CANBusId s2CANBus;
  private final CANBusId s3CANBus;
  private final CANBusId s4CANBus;
  private final int[] disabledCANIds;

  RobotConfig(Set<Subsystem> enabledSubsystems) {
    this(enabledSubsystems, new int[] {});
  }

  RobotConfig(Set<Subsystem> enabledSubsystems, int[] disabledCANIds) {
    this.enabledSubsystems = enabledSubsystems;
    this.driveCANBus = CANBusId.DRIVE;
    this.s0CANBus = CANBusId.SYSTEMCORE_0;
    this.s1CANBus = CANBusId.SYSTEMCORE_1;
    this.s2CANBus = CANBusId.SYSTEMCORE_2;
    this.s3CANBus = CANBusId.SYSTEMCORE_3;
    this.s4CANBus = CANBusId.SYSTEMCORE_4;
    this.disabledCANIds = disabledCANIds;
  }

  /**
   * Check if a subsystem is enabled in this configuration.
   *
   * @param subsystem The subsystem to check
   * @return true if the subsystem is enabled
   */
  public boolean isEnabled(Subsystem subsystem) {
    return enabledSubsystems.contains(subsystem);
  }

  public boolean isDisabled(Subsystem subsystem) {
    return !isEnabled(subsystem);
  }

  public boolean isCANIDDisabled(int canId) {
    return Util.isValueInArray(canId, disabledCANIds);
  }

  /**
   * Get all enabled subsystems for this configuration.
   *
   * @return A copy of the enabled subsystems set
   */
  public Set<Subsystem> getEnabledSubsystems() {
    return EnumSet.copyOf(enabledSubsystems);
  }

  public CANBusId driveCANBus() {
    return driveCANBus;
  }

  public CANBusId s0CANBus() {
    return s0CANBus;
  }

  public CANBusId s1CANBus() {
    return s1CANBus;
  }

  public CANBusId s2CANBus() {
    return s2CANBus;
  }

  public CANBusId s3CANBus() {
    return s3CANBus;
  }

  public CANBusId s4CANBus() {
    return s4CANBus;
  }
}
