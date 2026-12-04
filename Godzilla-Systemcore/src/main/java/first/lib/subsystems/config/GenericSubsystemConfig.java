package first.lib.subsystems.config;

import com.ctre.phoenix6.configs.TalonFXConfiguration;

import first.lib.subsystems.util.CANDeviceId;
import first.lib.subsystems.util.SubsystemUnit;
import first.lib.subsystems.util.TalonFXMotorType;

import java.util.ArrayList;
import java.util.List;

public class GenericSubsystemConfig {
  public class GenericMotorConfig {
    public String name = "UNNAMED";
    public CANDeviceId talonCANID;
    public TalonFXConfiguration fxConfig = new TalonFXConfiguration();
    public double kSignalUpdateHertz = 50.0;
    // Motor type for simulation
    public TalonFXMotorType motorType = TalonFXMotorType.KRAKEN_X44_FOC;
    private boolean isLeadMotor = false;

    public GenericSubsystemConfig getParent() {
      return GenericSubsystemConfig.this;
    }

    /** Sim only: the plant stops here (a hard stop); see {@link GenericSubsystemConfig#simHardStopMinUnits}. */
    public double getSimHardStopMinUnits() {
      return simHardStopMinUnits;
    }

    public double getSimHardStopMaxUnits() {
      return simHardStopMaxUnits;
    }

    public double getMinPositionUnits() {
      return minPositionUnits;
    }

    public double getMaxPositionUnits() {
      return maxPositionUnits;
    }

    public double getUnitToRotorRatio() {
      return unitToRotorRatio;
    }

    public double getUnitToRotorOffsetUnits() {
      return unitToRotorOffsetUnits;
    }

    public double getMomentOfInertia() {
      return momentOfInertia;
    }

    public boolean isLeadMotor() {
      return isLeadMotor;
    }
  }

  public enum FollowMode {
    NONE, FOLLOW, MULTI_BUS
  }

  public String name = "UNNAMED";
  public SubsystemUnit unit = SubsystemUnit.GENERIC;

  // Ratio of rotor to units for this talon. rotor * by this ratio should
  // be the units.
  // <1 is reduction, or torque goes up
  public double unitToRotorRatio = 1.0;
  public double minPositionUnits = Double.NEGATIVE_INFINITY;

  // Sim only: mechanical hard stops in subsystem units. The sim plant can't move past them (velocity into a stop is
  // dropped). Unlike min/maxPositionUnits, they don't clamp setpoints, so they don't change the real robot.
  public double simHardStopMinUnits = Double.NEGATIVE_INFINITY;
  public double simHardStopMaxUnits = Double.POSITIVE_INFINITY;
  public double maxPositionUnits = Double.POSITIVE_INFINITY;

  public double unitToRotorOffsetUnits = 0.0;

  // Moment of Inertia (KgMetersSquared) for sim
  public double momentOfInertia = 0.0001;

  public List<GenericMotorConfig> motorConfigs = new ArrayList<>();
  public FollowMode followMode = FollowMode.NONE;

  public GenericMotorConfig addMotorConfig() {
    GenericMotorConfig m = new GenericMotorConfig(); // implicitly this.new ...
    motorConfigs.add(m);
    return m;
  }

  public GenericMotorConfig addLeadMotorConfig() {
    GenericMotorConfig m = new GenericMotorConfig(); // implicitly this.new ...
    m.isLeadMotor = true;
    motorConfigs.add(m);
    return m;
  }
}
