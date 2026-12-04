package first.robot.subsystems.superstructure;

import first.robot.subsystems.drive.DriveConstants;
import first.lib.time.RobotTime;
import first.robot.RobotContainer;
import first.robot.RobotState;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.endeffector.EndEffector;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.SubsystemBase;

public class Superstructure extends SubsystemBase {

  // private static Superstructure superstructureSubsystem;
  private EndEffector endEffector;
  private Elevator elevator;
  private SuperstructureStateMachine stateMachine;

  public Superstructure(Elevator elevator, EndEffector endEffector, RobotContainer container) {
    this.endEffector = endEffector;
    this.elevator = elevator;
    this.stateMachine = new SuperstructureStateMachine(container);
    Logger.recordOutput("Superstructure/SubsystemOnline", true);
    System.out.println(SuperstructureState.NONE.printStateGroupInfo());
  }

  @Override
  public void periodic() {
    double timestamp = RobotTime.getTimestampSeconds();
    stateMachine.continueTransition();
    RobotState.setSuperstructureState(getCurrentState());
    RobotState.setSuperstructureTargetState(stateMachine.getTargetState());
    Logger.recordOutput("Superstructure/CurrentState", stateMachine.getCurrentState());
    Logger.recordOutput("Superstructure/TargetState", stateMachine.getTargetState());
    Logger.recordOutput(
        "Superstructure/SecondState",
        stateMachine.getSecondTargetState() == null
            ? "null"
            : stateMachine.getSecondTargetState().toString());
    Logger.recordOutput("Superstructure/CurrentTargetState", stateMachine.getCurrentTargetState());
    Logger.recordOutput(
        getName() + "/latencyPeriodicSec", RobotTime.getTimestampSeconds() - timestamp);
    Logger.recordOutput("CoralStateTracker/Coral State", CoralStateTracker.getCurrentPosition());
    Logger.recordOutput("Superstructure/ShortcutType", stateMachine.getShortcutType());
  }

  public Command setStateCommand(SuperstructureState state, String name) {
    return Commands.either(
        clearCommandsIfManualOverride()
            .andThen(new InstantCommand(() -> stateMachine.setTargetState(state)).withName(name)),
        new InstantCommand(() -> stateMachine.setTargetState(state)).withName(name),
        () -> RobotState.getSuperstructureManualOverrideMode());
  }

  public Command setStateCommand(Supplier<SuperstructureState> stateSupplier, String name) {
    return Commands.either(
        clearCommandsIfManualOverride()
            .andThen(
                new InstantCommand(() -> stateMachine.setTargetState(stateSupplier.get()))
                    .withName(name)),
        new InstantCommand(() -> stateMachine.setTargetState(stateSupplier.get())).withName(name),
        () -> RobotState.getSuperstructureManualOverrideMode());
  }

  public Command setStateCommand(SuperstructureState state, boolean setFuture, String name) {
    return Commands.either(
        clearCommandsIfManualOverride()
            .andThen(
                new InstantCommand(() -> stateMachine.setTargetState(state, setFuture, true))
                    .withName(name)),
        new InstantCommand(() -> stateMachine.setTargetState(state, setFuture, true))
            .withName(name),
        () -> RobotState.getSuperstructureManualOverrideMode());
  }

  public Command clearCommandsIfManualOverride() {
    return Commands.runOnce(() -> elevator.getCurrentCommand().cancel())
        .asProxy()
        .onlyIf(() -> elevator.getCurrentCommand() != null)
        .alongWith(
            Commands.runOnce(() -> endEffector.getCurrentCommand().cancel())
                .asProxy()
                .onlyIf(() -> endEffector.getCurrentCommand() != null))
        .asProxy()
        .alongWith(
            Commands.print("    WARNING: HARD CLEAR SUPERSTRUCTURE COMMANDS")
                .alongWith(Commands.runOnce(() -> stateMachine.hardSetIsTransitioning(false))));
  }

  public SuperstructureState getCurrentState() {
    return stateMachine.getCurrentState();
  }

  /** The state the superstructure is ultimately heading to (RobotState's superstructure target state). */
  public SuperstructureState getTargetState() {
    return stateMachine.getTargetState();
  }

  public SuperstructureState getCurrentTargetState() {
    return stateMachine.getCurrentTargetState();
  }

  public double calculateDynamicTranslationalAccelLimit() {

    // Get subsystem positions
    double elevatorHeight = elevator.getCurrentPosition(); // inches
    double endEffectorPivotPosition = endEffector.getCurrentPivotPosition(); // radians

    // E- elevator.height*b - intakePivot.height*c-(endEffectorPivot.height*a+elevator.height)*d
    double dynamicLimit = DriveConstants.MAX_TRANSLATIONAL_ACCEL
        - elevatorHeight * DriveConstants.DYNAMIC_ACCEL_WEIGHT_B
        - (endEffectorPivotPosition * DriveConstants.DYNAMIC_ACCEL_WEIGHT_A
            + elevatorHeight)
            * DriveConstants.DYNAMIC_ACCEL_WEIGHT_D;

    // Log individual components for debugging
    Logger.recordOutput("Superstructure/ElevatorHeight", elevatorHeight);
    Logger.recordOutput("Superstructure/EndEffectorPivotPosition", endEffectorPivotPosition);
    Logger.recordOutput("Superstructure/DynamicTranslationalLimit", dynamicLimit);

    return dynamicLimit;
  }

  // Uses the same formula as translational for now, but could be different in the future.
  public double calculateDynamicRotationalAccelLimit() {
    // Get subsystem positions
    double elevatorHeight = elevator.getCurrentPosition(); // inches
    double endEffectorPivotPosition = endEffector.getCurrentPivotPosition(); // radians

    // E - elevator.height*b - intakePivot.height*c-(endEffectorPivot.height*a+elevator.height)*d
    double dynamicLimit = DriveConstants.MAX_ROTATIONAL_ACCEL
        - elevatorHeight * DriveConstants.DYNAMIC_ACCEL_WEIGHT_B
        - (endEffectorPivotPosition * DriveConstants.DYNAMIC_ACCEL_WEIGHT_A
            + elevatorHeight)
            * DriveConstants.DYNAMIC_ACCEL_WEIGHT_D;

    Logger.recordOutput("Superstructure/DynamicRotationalLimit", dynamicLimit);

    return dynamicLimit;
  }
}
