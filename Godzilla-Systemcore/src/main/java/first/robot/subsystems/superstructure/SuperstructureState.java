package first.robot.subsystems.superstructure;

import first.robot.subsystems.elevator.ElevatorConstants;

import first.lib.util.Util;
import first.robot.subsystems.endeffector.EndEffectorConstants;
import first.robot.RobotContainer;
import java.util.EnumSet;
import java.util.Map;
import java.util.Set;
import java.util.function.Function;
import java.util.stream.Collectors;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.ParallelCommandGroup;

// This stores what subsystem values are in each state

public enum SuperstructureState {
  NONE(), CLIMB(
      SuperstructureConstants.CLIMB_ENDEFFECTOR_SAFE_RADIANS,
      SuperstructureConstants.STOW_ENDEFFECTOR_ROTATION_RADIANS), STOW(
          SuperstructureConstants.STOW_ELEVATOR_HEIGHT_METER,
          SuperstructureConstants.STOW_ENDEFFECTOR_ROTATION_RADIANS), STOW_CORAL(
              SuperstructureConstants.STOW_CORAL_ELEVATOR_HEIGHT_METER,
              SuperstructureConstants.STOW_CORAL_ENDEFFECTOR_ROTATION_RADIANS), STOW_ALGAE(
                  SuperstructureConstants.STOW_ALGAE_ELEVATOR_HEIGHT_METER,
                  SuperstructureConstants.STOW_ALGAE_ENDEFFECTOR_ROTATION_RADIANS), INTAKE_CORAL(
                      SuperstructureConstants.INTAKE_CORAL_ELEVATOR_HEIGHT_METER,
                      SuperstructureConstants.INTAKE_CORAL_ENDEFFECTOR_ROTATION_RADIANS), INTAKE_CORAL_L1(
                          SuperstructureConstants.INTAKE_CORAL_L1_ELEVATOR_HEIGHT_METER,
                          SuperstructureConstants.INTAKE_CORAL_L1_ENDEFFECTOR_ROTATION_RADIANS), INTAKE_ALGAE_GROUND(
                              SuperstructureConstants.ALGAE_GROUND_INTAKE_ELEVATOR_HEIGHT_METER,
                              SuperstructureConstants.ALGAE_GROUND_INTAKE_ENDEFFECTOR_ROTATION_RADIANS), FEED(
                                  SuperstructureConstants.FEED_ELEVATOR_HEIGHT_METER,
                                  SuperstructureConstants.FEED_ENDEFFECTOR_ROTATION_RADIANS), PRE_SCORE(
                                      SuperstructureConstants.L2_AIM_ELEVATOR_HEIGHT_METER,
                                      EndEffectorConstants.MAX_SAFE_ANGLE_RADIANS), L1_AIM(
                                          SuperstructureConstants.L1_AIM_ELEVATOR_HEIGHT_METER,
                                          SuperstructureConstants.L1_AIM_ENDEFFECTOR_ROTATION_RADIANS), L2_AIM(
                                              SuperstructureConstants.L2_AIM_ELEVATOR_HEIGHT_METER,
                                              SuperstructureConstants.L2_AIM_ENDEFFECTOR_ROTATION_RADIANS), L3_AIM(
                                                  SuperstructureConstants.L3_AIM_ELEVATOR_HEIGHT_METER,
                                                  SuperstructureConstants.L3_AIM_ENDEFFECTOR_ROTATION_RADIANS), L4_AIM(
                                                      SuperstructureConstants.L4_AIM_ELEVATOR_HEIGHT_METER,
                                                      SuperstructureConstants.L4_AIM_ENDEFFECTOR_ROTATION_RADIANS), L4_PRESCORE(
                                                          SuperstructureConstants.L4_PRESCORE_ELEVATOR_HEIGHT_METER,
                                                          SuperstructureConstants.L4_PRESCORE_ENDEFFECTOR_ROTATION_RADIANS), L2_AWAY_FROM_REEF(
                                                              SuperstructureConstants.L2_AIM_AWAY_FROM_REEF_ELEVATOR_HEIGHT_METER,
                                                              SuperstructureConstants.L2_AIM_AWAY_FROM_REEF_ENDEFFECTOR_ROTATION_RADIANS), L3_AWAY_FROM_REEF(
                                                                  SuperstructureConstants.L3_AIM_AWAY_FROM_REEF_ELEVATOR_HEIGHT_METER,
                                                                  SuperstructureConstants.L3_AIM_AWAY_FROM_REEF_ENDEFFECTOR_ROTATION_RADIANS), L4_AWAY_FROM_REEF(
                                                                      SuperstructureConstants.L4_AIM_AWAY_FROM_REEF_ELEVATOR_HEIGHT_METER,
                                                                      SuperstructureConstants.L4_AIM_AWAY_FROM_REEF_ENDEFFECTOR_ROTATION_RADIANS), L1_FADEAWAY(
                                                                          SuperstructureConstants.L1_FADEAWAY_ELEVATOR_HEIGHT_METER,
                                                                          SuperstructureConstants.L1_FADEAWAY_ENDEFFECTOR_ROTATION_RADIANS), L2_FADEAWAY(
                                                                              SuperstructureConstants.L2_FADEAWAY_ELEVATOR_HEIGHT_METER,
                                                                              SuperstructureConstants.L2_FADEAWAY_ENDEFFECTOR_ROTATION_RADIANS), L3_FADEAWAY(
                                                                                  SuperstructureConstants.L3_FADEAWAY_ELEVATOR_HEIGHT_METER,
                                                                                  SuperstructureConstants.L3_FADEAWAY_ENDEFFECTOR_ROTATION_RADIANS), L4_FADEAWAY(
                                                                                      SuperstructureConstants.L4_FADEAWAY_ELEVATOR_HEIGHT_METER,
                                                                                      SuperstructureConstants.L4_FADEAWAY_ENDEFFECTOR_ROTATION_RADIANS), ALGAE_HIGH_INTAKE(
                                                                                          SuperstructureConstants.ALGAE_HIGH_INTAKE_ELEVATOR_HEIGHT_METER,
                                                                                          SuperstructureConstants.ALGAE_HIGH_INTAKE_ENDEFFECTOR_ROTATION_RADIANS), ALGAE_LOW_INTAKE(
                                                                                              SuperstructureConstants.ALGAE_LOW_INTAKE_ELEVATOR_HEIGHT_METER,
                                                                                              SuperstructureConstants.ALGAE_LOW_INTAKE_ENDEFFECTOR_ROTATION_RADIANS), PROCESSOR_AIM(
                                                                                                  SuperstructureConstants.PROCESSOR_AIM_ELEVATOR_HEIGHT_METER,
                                                                                                  SuperstructureConstants.PROCESSOR_AIM_ENDEFFECTOR_ROTATION_RADIANS), BARGE_AIM_CENTER(
                                                                                                      SuperstructureConstants.BARGE_AIM_ELEVATOR_HEIGHT_METER,
                                                                                                      SuperstructureConstants.BARGE_AIM_CENTER_ENDEFFECTOR_ROTATION_RADIANS), BARGE_AIM_BACKWARD(
                                                                                                          SuperstructureConstants.BARGE_AIM_ELEVATOR_HEIGHT_METER,
                                                                                                          SuperstructureConstants.BARGE_AIM_FORWARD_ENDEFFECTOR_ROTATION_RADIANS), BARGE_AIM_FORWARD(
                                                                                                              SuperstructureConstants.BARGE_AIM_ELEVATOR_HEIGHT_METER,
                                                                                                              SuperstructureConstants.BARGE_AIM_BACKWARD_ENDEFFECTOR_ROTATION_RADIANS), CORAL_STUCK_UNDER_FEEDER(
                                                                                                                  SuperstructureConstants.CORAL_STUCK_UNDER_FEEDER_ELEVATOR_HEIGHT_METER,
                                                                                                                  SuperstructureConstants.CORAL_STUCK_UNDER_FEEDER_ENDEFFECTOR_ROTATION_RADIANS);

  private final double elevatorHeight;
  private final double endEffectorRotation;

  private final Function<RobotContainer, Command> commandSupplier;

  SuperstructureState(double elevatorHeight, double endEffectorRotation) {
    this.elevatorHeight = elevatorHeight;
    this.endEffectorRotation = endEffectorRotation;
    this.commandSupplier = (container) -> new ParallelCommandGroup(
        container.getElevator().moveElevatorCommand(() -> elevatorHeight),
        container
            .getEndEffector()
            .moveEndEffectorCommand(
                () -> endEffectorRotation,
                () -> container.getElevator()
                    .getVelocity() > ElevatorConstants.END_EFFECTOR_SLOT1_ELEVATOR_SPEED_METERS_PER_SEC ? 1 : 0));
  }

  SuperstructureState() {
    this.elevatorHeight = 0;
    this.endEffectorRotation = 0;
    this.commandSupplier = (container) -> Commands.none();
  }

  public double getElevatorHeight() {
    return this.elevatorHeight;
  }

  public double getEndEffectorRotation() {
    return this.endEffectorRotation;
  }

  public Command getCommand(RobotContainer container) {
    if (commandSupplier == null) {
      return Commands.none();
    }
    return this.commandSupplier.apply(container);
  }

  public enum TransitionShortcutType {
    NONE, LOW_IN_TO_OUT, OUT_TO_HIGH_IN, OUT_TO_LOW_IN, HIGH_IN_TO_OUT
  }

  // run the guaranteed safe transition while it's unsafe to skip
  public Command getAsTransitionCommand(
      RobotContainer container, TransitionShortcutType shortcutType) {
    return Commands.select(
        Map.of(
            TransitionShortcutType.NONE,
            this.getCommand(container),
            // only be in transition if the elevator current position is less than the safe low
            // amount
            TransitionShortcutType.LOW_IN_TO_OUT,
            this.getCommand(container).onlyWhile(() -> !container.getEndEffector().isPivotSafe()),
            // only be in transition if the elevator current position is less than the safe low
            // amount
            TransitionShortcutType.OUT_TO_HIGH_IN,
            this.getCommand(container)
                .onlyWhile(
                    () -> container.getElevator()
                        .getCurrentPosition() < SuperstructureConstants.HIGH_IN_SAFE_ELEVATOR_HEIGHT_METERS),
            // only be in transition if the elevator current position is less than the safe low
            // amount
            TransitionShortcutType.OUT_TO_LOW_IN,
            this.getCommand(container)
                .onlyWhile(
                    () -> container.getElevator()
                        .getCurrentPosition() > SuperstructureConstants.LOW_IN_SAFE_ELEVATOR_HEIGHT_METERS),
            // only be in transition if the elevator current position is less than the safe low
            // amount
            TransitionShortcutType.HIGH_IN_TO_OUT,
            this.getCommand(container).onlyWhile(() -> !container.getEndEffector().isPivotSafe())),
        () -> shortcutType);
  }

  public boolean isL4State() {
    switch (this) {
      case L4_AIM, L4_FADEAWAY, L4_AWAY_FROM_REEF:
        return true;
      default:
        return false;
    }
  }

  public boolean isCoralState() {
    switch (this) {
      case STOW_CORAL,
          INTAKE_CORAL,
          INTAKE_CORAL_L1,
          L1_AIM,
          L2_AIM,
          L3_AIM,
          L4_AIM,
          L4_PRESCORE,
          L1_FADEAWAY,
          L2_FADEAWAY,
          L3_FADEAWAY,
          L4_FADEAWAY,
          L2_AWAY_FROM_REEF,
          L3_AWAY_FROM_REEF,
          L4_AWAY_FROM_REEF:
        return true;
      default:
        return false;
    }
  }

  public boolean isUprightScoringState() {
    switch (this) {
      case L2_AIM,
          L3_AIM,
          L4_AIM,
          L2_FADEAWAY,
          L3_FADEAWAY,
          L4_FADEAWAY,
          L2_AWAY_FROM_REEF,
          L3_AWAY_FROM_REEF,
          L4_AWAY_FROM_REEF:
        return true;
      default:
        return false;
    }
  }

  public boolean isNonL4ScoringState() {
    switch (this) {
      case L2_AIM,
          L3_AIM,
          L2_FADEAWAY,
          L3_FADEAWAY,
          L2_AWAY_FROM_REEF,
          L3_AWAY_FROM_REEF,
          BARGE_AIM_BACKWARD,
          BARGE_AIM_CENTER,
          BARGE_AIM_FORWARD:
        return true;
      default:
        return false;
    }
  }

  public boolean isL1ScoringState() {
    switch (this) {
      case L1_AIM, L1_FADEAWAY:
        return true;
      default:
        return false;
    }
  }

  public boolean isCoralScoringState() {
    return isUprightScoringState() || isL1ScoringState();
  }

  public boolean isAlgaeScoringState() {
    switch (this) {
      case PROCESSOR_AIM, BARGE_AIM_BACKWARD, BARGE_AIM_FORWARD:
        return true;
      default:
        return false;
    }
  }

  public boolean isScoringState() {
    return isCoralScoringState() || isAlgaeScoringState();
  }

  public boolean isFadeawayState() {
    switch (this) {
      case L1_FADEAWAY, L2_FADEAWAY, L3_FADEAWAY, L4_FADEAWAY, L2_AIM, L3_AIM:
        return true;
      default:
        return false;
    }
  }

  public boolean isHandoffState() {
    switch (this) {
      case STOW, STOW_CORAL, INTAKE_CORAL, INTAKE_CORAL_L1, FEED:
        return true;
      default:
        return false;
    }
  }

  // return a set of all the states you can go to from this state
  @SuppressWarnings("unchecked")
  public Set<SuperstructureState> getAllowedDestinationStates() {

    if (this == NONE) {
      return EnumSet.of(STOW);
    } else if (lowInStates().contains(this)) { // low in states
      return Util.mergeSets(lowOutStates(), lowInStates());
    } else if (lowOutStates().contains(this)) { // low out states
      return Util.mergeSets(lowOutStates(), lowInStates(), highOutStates(), middleOutStates());
    } else if (middleOutStates().contains(this)) { // Middle out states
      return Util.mergeSets(lowOutStates(), highOutStates(), middleOutStates());
    } else if (highOutStates().contains(this)) { // high out states
      return Util.mergeSets(lowOutStates(), highInStates(), highOutStates(), middleOutStates());
    } else if (highInStates().contains(this)) { // high in states
      return Util.mergeSets(highOutStates(), highInStates());
    }
    return EnumSet.of(NONE);
  }

  // takes in all the states and gets rid of the ones that don't match the filter, then returns the
  // remaining states
  private Set<SuperstructureState> lowInStates() {
    return EnumSet.allOf(SuperstructureState.class).stream()
        .filter(SuperstructureState::isLowInFilter)
        .collect(Collectors.toCollection(() -> EnumSet.noneOf(SuperstructureState.class)));
  }

  private Set<SuperstructureState> lowOutStates() {
    return EnumSet.allOf(SuperstructureState.class).stream()
        .filter(SuperstructureState::isLowOutFilter)
        .collect(Collectors.toCollection(() -> EnumSet.noneOf(SuperstructureState.class)));
  }

  private Set<SuperstructureState> middleOutStates() {
    return EnumSet.allOf(SuperstructureState.class).stream()
        .filter(SuperstructureState::isMiddleOutFilter)
        .collect(Collectors.toCollection(() -> EnumSet.noneOf(SuperstructureState.class)));
  }

  private Set<SuperstructureState> highOutStates() {
    return EnumSet.allOf(SuperstructureState.class).stream()
        .filter(SuperstructureState::isHighOutFilter)
        .collect(Collectors.toCollection(() -> EnumSet.noneOf(SuperstructureState.class)));
  }

  private Set<SuperstructureState> highInStates() {
    return EnumSet.allOf(SuperstructureState.class).stream()
        .filter(SuperstructureState::isHighInFilter)
        .collect(Collectors.toCollection(() -> EnumSet.noneOf(SuperstructureState.class)));
  }

  public boolean isLowIn() {
    return lowInStates().contains(this);
  }

  public boolean isLowOut() {
    return lowOutStates().contains(this);
  }

  public boolean isMiddleOut() {
    return middleOutStates().contains(this);
  }

  public boolean isHighOut() {
    return highOutStates().contains(this);
  }

  public boolean isHighIn() {
    return highInStates().contains(this);
  }

  // superstructure filters
  private boolean isMiddleOutFilter() { // if we're between the safe low and safe high, but endeffector safe
    return this != NONE
        && this.getElevatorHeight() >= SuperstructureConstants.LOW_IN_SAFE_ELEVATOR_HEIGHT_METERS
        && this.getElevatorHeight() <= SuperstructureConstants.HIGH_IN_SAFE_ELEVATOR_HEIGHT_METERS
        && this.getEndEffectorRotation() >= EndEffectorConstants.MIN_SAFE_ANGLE_RADIANS
        && this.getEndEffectorRotation() <= EndEffectorConstants.MAX_SAFE_ANGLE_RADIANS;
  }

  private boolean isLowOutFilter() { // if we're below the safe low, but endeffector safe
    return this != NONE
        && this.getElevatorHeight() <= SuperstructureConstants.LOW_IN_SAFE_ELEVATOR_HEIGHT_METERS
        && this.getEndEffectorRotation() >= EndEffectorConstants.MIN_SAFE_ANGLE_RADIANS
        && this.getEndEffectorRotation() <= EndEffectorConstants.MAX_SAFE_ANGLE_RADIANS;
  }

  private boolean isHighOutFilter() { // if we're above the safe low, but endeffector safe
    return this != NONE
        && this.getElevatorHeight() >= SuperstructureConstants.HIGH_IN_SAFE_ELEVATOR_HEIGHT_METERS
        && this.getEndEffectorRotation() >= EndEffectorConstants.MIN_SAFE_ANGLE_RADIANS
        && this.getEndEffectorRotation() <= EndEffectorConstants.MAX_SAFE_ANGLE_RADIANS;
  }

  private boolean isHighInFilter() { // if we're above the safe low, and endeffector not safe
    return this != NONE
        && this.getElevatorHeight() >= SuperstructureConstants.HIGH_IN_SAFE_ELEVATOR_HEIGHT_METERS
        && this.getEndEffectorRotation() >= EndEffectorConstants.MAX_SAFE_ANGLE_RADIANS;
  }

  private boolean isLowInFilter() { // if we're below the safe low, and endeffector not safe
    return this != NONE
        && this.getElevatorHeight() <= SuperstructureConstants.LOW_IN_SAFE_ELEVATOR_HEIGHT_METERS
        && this.getEndEffectorRotation() <= EndEffectorConstants.MIN_SAFE_ANGLE_RADIANS;
  }

  public String printStateGroupInfo() {
    return "LOW IN: "
        + lowInStates().toString()
        + "LOW OUT: "
        + lowOutStates().toString()
        + "MIDDLE OUT: "
        + middleOutStates().toString()
        + "HIGH OUT: "
        + highOutStates().toString()
        + "HIGH IN: "
        + highInStates().toString();
  }
}
