package first.robot.subsystems.elevator;

import first.lib.subsystems.GenericSubsystem;
import first.lib.subsystems.config.GenericSubsystemConfig;
import first.lib.subsystems.io.base.MotorIO;
import first.lib.util.LoggedTunableNumber;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.Trigger;
import org.wpilib.math.util.MathUtil;

/*
 * ********** COLLISION AVOIDANCE SOLUTION: Elevator class gets SS instance, defaul command sets to correct position
 * (periodicially)
 ***********/

public class Elevator extends GenericSubsystem<MotorIO> {

  private static final LoggedTunableNumber elevatorVolts = new LoggedTunableNumber("Elevator/TestVolts", 1.0);

  // Tunable numbers for manual testing
  private static final LoggedTunableNumber elevatorKP = new LoggedTunableNumber("Elevator/ElevatorKP",
      ElevatorConstants.Tunable_ELEVATOR_kP);
  private static final LoggedTunableNumber elevatorKI = new LoggedTunableNumber("Elevator/ElevatorKI",
      ElevatorConstants.Tunable_ELEVATOR_kI);
  private static final LoggedTunableNumber elevatorKD = new LoggedTunableNumber("Elevator/ElevatorKD",
      ElevatorConstants.Tunable_ELEVATOR_kD);
  private static final LoggedTunableNumber elevatorKG = new LoggedTunableNumber("Elevator/ElevatorKG",
      ElevatorConstants.Tunable_ELEVATOR_kG);
  private static final LoggedTunableNumber elevatorKS = new LoggedTunableNumber("Elevator/ElevatorKS",
      ElevatorConstants.Tunable_ELEVATOR_kS);
  private static final LoggedTunableNumber elevatorVelo = new LoggedTunableNumber("Elevator/ElevatorVelo",
      ElevatorConstants.Tunable_ELEVATOR_Velo);
  private static final LoggedTunableNumber elevatorAccel = new LoggedTunableNumber("Elevator/ElevatorAccel",
      ElevatorConstants.Tunable_ELEVATOR_Accel);
  private static final LoggedTunableNumber elevatorJerk = new LoggedTunableNumber("Elevator/ElevatorJerk",
      ElevatorConstants.Tunable_ELEVATOR_Jerk);

  private double setpoint;
  private boolean isZeroed = false;

  public Elevator(GenericSubsystemConfig config, boolean disabled) {
    super(config, disabled);
    // No neutral default (as in 336e31e): the Talon holds the last MotionMagic setpoint between commands.
    removeDefaultCommand();
    setCurrentPositionAsZero();
    isZeroed = true;
    System.out.println("====================Elevator Subsystem Online====================");
  }

  @Override
  public void periodic() {
    super.periodic();
    autoHome();
    Logger.recordOutput("Elevator/isZeroed", isZeroed);
    // Logger.recordOutput("Elevator/foreignObjectDetected", checkForJam());

  }

  public void setTargetPositionCommand(double position) {
    position = Math.clamp(
        position,
        ElevatorConstants.ELEVATOR_ZERO_SETPOINT_METER,
        ElevatorConstants.ELEVATOR_MAX_SETPOINT_METER);
    setpoint = position;
    setMotionMagicSetpointImpl(position, 0);
  }

  @AutoLogOutput(key = "Elevator/InSetpointTolerance")
  public boolean isInToleranceSetpoint() {
    return MathUtil.isNear(
        setpoint, this.getCurrentPosition(), ElevatorConstants.ELEVATOR_SETPOINT_TOLERANCE_METER);
  }

  public double getTargetPosition() {
    return setpoint;
  }

  public double getMotorVelocityRPS() {
    return getVelocity();
  }

  public Command moveElevatorCommand(DoubleSupplier heightSupplier) {
    return Commands.sequence(
        this.setTargetPositionCommand(heightSupplier), this.waitUntilTargetPositionCommand());
  }

  /** One-shot: commands the clamped height when it runs; the Talon keeps the MotionMagic request afterwards. */
  public Command setTargetPositionCommand(DoubleSupplier heightSupplier) {
    return Commands.runOnce(() -> setTargetPositionCommand(heightSupplier.getAsDouble()), this)
        .withName("Elevator SetTargetPosition");
  }

  public Command waitUntilTargetPositionCommand() {
    return Commands.waitUntil(() -> isInToleranceSetpoint());
  }

  public Command elevatorSTOP() {
    return voltageCommand(() -> 0.0);
  }

  public Command elevatorUP() {
    return voltageCommand(elevatorVolts);
  }

  public Command elevatorDWN() {
    return voltageCommand(() -> -elevatorVolts.getAsDouble());
  }

  public double getCurrentPosition() {
    return getPosition();
  }

  private boolean checkForJam() {
    return false; // disabling check for Jam since it's untested. At least the homing works now

    // if (isHomingComplete()) {
    // return false;
    // } else if (io.checkMotorsStalled()
    // && getCurrentPosition()
    // >= ElevatorConstants.ELEVATOR_MAX_SETPOINT_METER
    // - ElevatorConstants.STALLED_TOLERANCE_METERES) {
    // // false alarm, elevator is stalling at the top
    // setTargetPositionCommand(ElevatorConstants.ELEVATOR_MAX_SETPOINT_METER);
    // return false;
    // } else {
    // return io.checkMotorsStalled();
    // }
  }

  private boolean isHomingComplete() {
    // Check if homing is complete using the same logic as checkForJam for bottom detection
    if (isMotorStalled(ElevatorConstants.STALLED_CURRENT, ElevatorConstants.STALLED_METERS_PER_SEC)
        && !isZeroed) {
      // at the bottom hardstop?
      if (MathUtil.isNear(0.0, getCurrentPosition(), ElevatorConstants.STALLED_TOLERANCE_METERS)) {
        setCurrentPosition(0.0); // re-zero the encoder, as in 336e31e
        isZeroed = true;
        return true;
      }
      // at the top hardstop?
      if (MathUtil.isNear(
          ElevatorConstants.ELEVATOR_MAX_SETPOINT_METER,
          getCurrentPosition(),
          ElevatorConstants.STALLED_TOLERANCE_METERS)) {
        setCurrentPosition(ElevatorConstants.ELEVATOR_MAX_SETPOINT_METER); // re-zero, as in 336e31e
        isZeroed = true;
        return true;
      }
    }
    return false;
  }

  private void autoHome() {
    // Check if homing is complete using the same logic as checkForJam for bottom detection
    if (isMotorStalled(ElevatorConstants.STALLED_CURRENT, ElevatorConstants.STALLED_METERS_PER_SEC)) {
      // at the bottom hardstop?
      if (MathUtil.isNear(0.0, getCurrentPosition(), ElevatorConstants.STALLED_TOLERANCE_METERS)) {
        setCurrentPosition(0.0); // re-zero the encoder, as in 336e31e
        isZeroed = true;
      }
      // at the top hardstop?
      if (MathUtil.isNear(
          ElevatorConstants.ELEVATOR_MAX_SETPOINT_METER,
          getCurrentPosition(),
          ElevatorConstants.STALLED_TOLERANCE_METERS)) {
        setCurrentPosition(ElevatorConstants.ELEVATOR_MAX_SETPOINT_METER); // re-zero, as in 336e31e
        isZeroed = true;
      }
    }
  }

  private boolean isManualHomingComplete() {
    if (isMotorStalled(ElevatorConstants.STALLED_CURRENT, ElevatorConstants.STALLED_METERS_PER_SEC)) {
      setCurrentPosition(0.0); // re-zero the encoder, as in 336e31e
      isZeroed = true;
      return true;
    }
    return false;
  }

  public Command manualSetElevatorZero() {
    isZeroed = true;
    return Commands.runOnce(() -> setCurrentPositionAsZero(), this);
  }

  public Command dejamElevator() {
    return Commands.runOnce(
        () -> setTargetPositionCommand(
            getCurrentPosition() + ElevatorConstants.DEJAM_DISTANCE_METERS),
        this);
  }

  /** Command to home the elevator by running it slowly downward until it zeros. */
  public Command homeElevator() {
    return voltageCommand(() -> ElevatorConstants.ELEVATOR_HOMING_VOLTAGE)
        .until(() -> isHomingComplete())
        .withTimeout(ElevatorConstants.HOMING_TIMEOUT_SECONDS)
        .finallyDo(() -> elevatorSTOP())
        .withName("HomeElevator");
  }

  /** Command to home the elevator by running it slowly downward until it zeros. */
  public Command manualHomeElevator() {
    return voltageCommand(() -> ElevatorConstants.ELEVATOR_HOMING_VOLTAGE)
        .until(() -> isManualHomingComplete())
        .withTimeout(ElevatorConstants.HOMING_TIMEOUT_SECONDS)
        .finallyDo(() -> elevatorSTOP())
        .withName("ManualHomeElevator");
  }

  public Trigger elevatorObjectTrigger = new Trigger(() -> checkForJam()).debounce(
      ElevatorConstants.DEJAM_DEBOUNCE_SECONDS);
}
