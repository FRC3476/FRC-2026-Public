package first.robot.subsystems.climb;

import first.lib.subsystems.GenericSubsystem;
import first.lib.subsystems.config.GenericSubsystemConfig;
import first.lib.subsystems.io.base.MotorIO;
import first.lib.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.Trigger;
import org.wpilib.hardware.discrete.DigitalInput;
import org.wpilib.system.Timer;

public class Climber extends GenericSubsystem<MotorIO> {

  public enum ClimbState {
    STOWED, DEPLOYING, DEPLOYED, CLIMBING, CLIMBED
  }

  public enum LimitSwitchState {
    NONE, LATCHING, LATCHED
  }

  private static ClimbState climbState = ClimbState.STOWED;

  public static LimitSwitchState limitSwitchState = LimitSwitchState.NONE;

  private static double latchedTimestamp = 0.0;

  // Tunable numbers for manual testing and gravity compensation
  private static final LoggedTunableNumber climberVolts = new LoggedTunableNumber("Climber/DeployVolts", 1);
  protected final DigitalInput limitSwitch;

  public Climber(GenericSubsystemConfig config, boolean disabled) {
    super(config, disabled);
    setCurrentPositionAsZero();
    limitSwitch = new DigitalInput(ClimbConstants.LIMIT_SWITCH_PIN);
    limitSwitchLatching()
        .onTrue(Commands.runOnce(() -> setLimitSwitchState(LimitSwitchState.LATCHING)));
    limitSwitchLatched()
        .onTrue(Commands.runOnce(() -> setLimitSwitchState(LimitSwitchState.LATCHED)));
  }

  @Override
  public void periodic() {
    super.periodic();
    if (Timer.getMonotonicTimestamp() - latchedTimestamp > ClimbConstants.CLIMB_LATCHED_RESET_SECONDS
        && limitSwitchState == LimitSwitchState.LATCHED) {
      if (getLimitSwitch()) {
        setLimitSwitchState(LimitSwitchState.LATCHING);
      } else {
        setLimitSwitchState(LimitSwitchState.NONE);
      }
    }
    Logger.recordOutput("Climber/ClimbState", climbState);
    Logger.recordOutput("Climber/LimitSwitchState", limitSwitchState);
  }

  // public boolean isOK() {
  // return inputs.motorConnected();
  // }

  // public Command setClimbState(ClimbState state) {
  // return Commands.runOnce(() -> climbState = state, this).asProxy().withName("Set Climb
  // State");
  // }

  public boolean getLimitSwitch() {
    return !limitSwitch.get();
  }

  public static void setClimbState(ClimbState state) {
    climbState = state;
  }

  public static ClimbState getClimbState() {
    return climbState;
  }

  public static void setLimitSwitchState(LimitSwitchState state) {
    limitSwitchState = state;
    if (state == LimitSwitchState.LATCHED) {
      latchedTimestamp = Timer.getMonotonicTimestamp();
    }
  }

  public Command climbVoltOut() {
    return voltageCommand(climberVolts);
  }

  public Command climbDeploy() {
    return climbDeployToPosition(
        ClimbConstants.CLIMB_DEPLOY_POSITION, ClimbConstants.CLIMB_DEPLOY_VOLTAGE)
        .alongWith(Commands.runOnce(() -> Climber.setClimbState(ClimbState.DEPLOYING)))
        .andThen(Commands.runOnce(() -> Climber.setClimbState(ClimbState.DEPLOYED)));
  }

  public Command climbClimb() {
    return climbDeployToPosition(
        ClimbConstants.CLIMB_CLIMB_POSITION, ClimbConstants.CLIMB_CLIMB_VOLTAGE)
        .alongWith(Commands.runOnce(() -> Climber.setClimbState(ClimbState.CLIMBING)))
        .andThen(Commands.runOnce(() -> Climber.setClimbState(ClimbState.CLIMBED)));
  }

  public Command climbDeployToPosition(double position, double voltage) {
    if (getPosition() > position) {
      return climbSTOP();
    }
    return climbOut(voltage).until(() -> getPosition() > position).andThen(climbSTOP());
  }

  public Command climbDeployToPosition(double position) {
    if (getPosition() > position) {
      return climbSTOP();
    }
    return climbOut().until(() -> getPosition() > position).andThen(climbSTOP());
  }

  public Command climbOut(double voltage) {
    return voltageCommand(() -> voltage);
  }

  public Command climbOut() {
    return voltageCommand(climberVolts);
  }

  public Command climbSTOP() {
    return Commands.runOnce(() -> setVoltageImpl(0.0), this).withName("Climb Stop");
  }

  public Command climbRun() {
    return voltageCommand(() -> 12);
  }

  public Trigger climbFinished() {
    return new Trigger(
        () -> isMotorStalled(ClimbConstants.STALL_AMPS, ClimbConstants.STALL_VELOCITY));
  }

  public Trigger limitSwitchLatching() {
    return new Trigger(
        () -> limitSwitchState == LimitSwitchState.NONE
            && getLimitSwitch()
            && climbState != ClimbState.STOWED);
  }

  public Trigger limitSwitchLatched() {
    return new Trigger(
        () -> limitSwitchState == LimitSwitchState.LATCHING
            && !getLimitSwitch()
            && climbState != ClimbState.STOWED);
  }
}
