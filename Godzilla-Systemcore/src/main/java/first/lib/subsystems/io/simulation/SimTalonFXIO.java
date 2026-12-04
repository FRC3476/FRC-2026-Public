package first.lib.subsystems.io.simulation;

import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.sim.ChassisReference;

import first.lib.subsystems.config.GenericSubsystemWithCanCoderConfig;
import first.lib.subsystems.config.GenericSubsystemConfig.GenericMotorConfig;
import first.lib.subsystems.io.real.TalonFXIO;
import first.lib.time.RobotTime;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;

public class SimTalonFXIO extends TalonFXIO {
  // Single shared Notifier for all SimTalonFXIO instances to prevent thread starvation
  private static final List<SimTalonFXIO> instances = new ArrayList<>();
  private static Notifier sharedSimNotifier = null;

  protected DCMotorSim sim;
  protected double lastUpdateTimestamp = 0.0;
  protected Optional<Double> overrideRPS = Optional.empty();
  protected Optional<Double> overridePos = Optional.empty();

  // Used to handle mechanisms that wrap.
  protected boolean invertVoltage = false;

  protected AtomicReference<Double> lastRotations = new AtomicReference<>((double) 0.0);
  protected AtomicReference<Double> lastRPS = new AtomicReference<>((double) 0.0);

  protected double getSimRatio() {
    return config.getUnitToRotorRatio();
  }

  public SimTalonFXIO(GenericMotorConfig config) {
    this(config,
        new DCMotorSim(Models.singleJointedArmFromPhysicalConstants(config.motorType.getDCMotor(1),
            config.getMomentOfInertia(), 1.0 / config.getUnitToRotorRatio()), config.motorType.getDCMotor(1), 0.001,
            0.001));
  }

  public SimTalonFXIO(GenericMotorConfig config, DCMotorSim sim) {
    super(config);
    this.sim = sim;
    var simState = talon.getSimState();
    simState.Orientation = (config.fxConfig.MotorOutput.Inverted == InvertedValue.Clockwise_Positive)
        ? ChassisReference.Clockwise_Positive
        : ChassisReference.CounterClockwise_Positive;
    simState.setMotorType(config.motorType.getSimMotorType());
    /* Run simulation at a faster rate so PID gains behave more reasonably */
    synchronized (instances) {
      instances.add(this);
      if (sharedSimNotifier == null) {
        sharedSimNotifier = new Notifier(() -> {
          double totalCurrentDraw = 0.0;
          synchronized (instances) {
            for (SimTalonFXIO inst : instances) {
              inst.updateSimState();
              totalCurrentDraw += inst.getSimCurrentDraw();
            }
          }
          RoboRioSim.setVInVoltage(BatterySim.calculateDefaultBatteryLoadedVoltage(totalCurrentDraw));
        });
        sharedSimNotifier.startPeriodic(0.005);
      }
    }
  }

  // Need to use rad of the mechanism itself.
  public void setPositionRad(double rad) {
    sim.setAngle((config.fxConfig.MotorOutput.Inverted == InvertedValue.Clockwise_Positive ? -1.0 : 1.0) * rad);
    Logger.recordOutput(config.name + "/Sim/setPositionRad", rad);
  }

  protected double addFriction(double motorVoltage, double frictionVoltage) {
    if (Math.abs(motorVoltage) < frictionVoltage) {
      motorVoltage = 0.0;
    } else if (motorVoltage > 0.0) {
      motorVoltage -= frictionVoltage;
    } else {
      motorVoltage += frictionVoltage;
    }
    return motorVoltage;
  }

  public Supplier<SimCanCoderIO.SimCanCoderState> getSupplierForCancoder(GenericSubsystemWithCanCoderConfig c) {
    return () -> {
      var a = new SimCanCoderIO.SimCanCoderState();
      a.positionRotations = lastRotations.get() * c.getCanCodertoRotorRatio();
      a.velocityRotations = lastRPS.get() * c.getCanCodertoRotorRatio();
      return a;
    };
  }

  /**
   * Gravity on the mechanism, as the voltage that a perfectly tuned Slot0 kG cancels. The DCMotorSim plant has no
   * gravity of its own, so without this the Talon's kG feedforward pushes arms and elevators off their setpoints in
   * sim.
   */
  protected double getSimGravityVolts(double rotorRotations) {
    var slot = config.fxConfig.Slot0;
    if (slot.kG == 0.0) {
      return 0.0;
    }
    if (slot.GravityType == GravityTypeValue.Elevator_Static) {
      return slot.kG;
    }
    var feedback = config.fxConfig.Feedback;
    double rotorPerMechanism = feedback.SensorToMechanismRatio
        * (feedback.FeedbackSensorSource == FeedbackSensorSourceValue.RotorSensor ? 1.0 : feedback.RotorToSensorRatio);
    double mechanismRotations = rotorRotations / rotorPerMechanism + slot.GravityArmPositionOffset;
    return slot.kG * Math.cos(Units.rotationsToRadians(mechanismRotations));
  }

  /**
   * The sim plant angle (rad) for a position in subsystem units: units -> Talon rotations (unitToRotorRatio, offset) ->
   * raw rotor rotations (SensorToMechanism, and RotorToSensor for a remote or fused sensor) -> plant angle (the inverse
   * of the rotor position updateSimState() reports).
   */
  protected double simAngleForUnits(double units) {
    if (Double.isInfinite(units)) {
      return units;
    }
    var feedback = config.fxConfig.Feedback;
    double rotorPerTalonRotation = feedback.SensorToMechanismRatio
        * (feedback.FeedbackSensorSource == FeedbackSensorSourceValue.RotorSensor ? 1.0 : feedback.RotorToSensorRatio);
    double rawRotor = (units - config.getUnitToRotorOffsetUnits()) / config.getUnitToRotorRatio()
        * rotorPerTalonRotation;
    return Units.rotationsToRadians(rawRotor * getSimRatio());
  }

  /** Holds the plant inside the configured hard stops, dropping any velocity into a stop. */
  private void applyHardStops() {
    double min = simAngleForUnits(config.getSimHardStopMinUnits());
    double max = simAngleForUnits(config.getSimHardStopMaxUnits());
    if (min > max) { // a negative unit ratio flips the order
      double t = min;
      min = max;
      max = t;
    }
    double pos = sim.getAngularPosition();
    double vel = sim.getAngularVelocity();
    if (pos < min) {
      sim.setState(min, Math.max(0.0, vel));
    } else if (pos > max) {
      sim.setState(max, Math.min(0.0, vel));
    }
  }

  public void setInvertVoltage(boolean invertVoltage) {
    this.invertVoltage = invertVoltage;
  }

  private volatile SimTalonFXIO plantLeader = null;

  /**
   * Couples this motor to another motor on the same mechanism (a follower to its leader): this motor's plant copies the
   * leader's state instead of integrating on its own. Each motor's plant carries its share of the inertia, so the
   * leader's plant, driven by one motor, has the dynamics of the whole mechanism; without the coupling, independent
   * plants drift apart through the friction deadband.
   */
  public void sharePlantWith(SimTalonFXIO leader) {
    plantLeader = leader == this ? null : leader;
  }

  protected double getSimCurrentDraw() {
    return sim.getCurrentDraw();
  }

  protected void updateSimState() {
    var simState = talon.getSimState();
    simState.setSupplyVoltage(RobotController.getBatteryVoltage());

    double simVoltage = addFriction(simState.getMotorVoltage() - getSimGravityVolts(lastRotations.get()), 0.25);
    simVoltage = (invertVoltage) ? -simVoltage : simVoltage;
    sim.setInput(simVoltage);

    double timestamp = RobotTime.getTimestampSeconds();
    if (lastUpdateTimestamp == 0.0) {
      lastUpdateTimestamp = timestamp; // first update: no elapsed time (not the whole FPGA uptime)
    }
    SimTalonFXIO leader = plantLeader;
    if (leader != null) {
      sim.setState(leader.sim.getAngularPosition(), leader.sim.getAngularVelocity());
    } else {
      sim.update(timestamp - lastUpdateTimestamp);
    }
    lastUpdateTimestamp = timestamp;

    applyHardStops();
    overridePos.ifPresent(aDouble -> sim.setAngle(aDouble));

    // Mutate rotor position
    double simPositionRads = sim.getAngularPosition();
    double rotorPosition = Units.radiansToRotations(simPositionRads) / getSimRatio();
    lastRotations.set(rotorPosition);
    simState.setRawRotorPosition(rotorPosition);

    // Mutate rotor vel
    double rotorVel = Units.radiansToRotations(sim.getAngularVelocity()) / getSimRatio();
    lastRPS.set(rotorVel);
    simState.setRotorVelocity(overrideRPS.isEmpty() ? rotorVel : overrideRPS.get());
  }

  public void overrideRPS(Optional<Double> rps) {
    overrideRPS = rps;
  }

  // This is the position in radians of the mechanism.
  public void overridePos(Optional<Double> pos) {
    overridePos = pos;
  }

  public double getIntendedRPS() {
    return lastRPS.get();
  }
}
