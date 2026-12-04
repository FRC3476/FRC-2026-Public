package first.robot.subsystems.superstructure;

import first.lib.subsystems.VirtualSubsystem;
import first.robot.subsystems.endeffector.Claw;
import first.robot.subsystems.feeder.Feeder;

/**
 * Feeds the feeder and end-effector CANranges to CoralStateTracker each loop, before the intake and claw managers run
 * (so their transitions see this loop's sensors) and in the order the tracker has always received them: back feeder,
 * front feeder, first end effector, second end effector. The intake sensor is updated after the scheduler by
 * IntakeManager.
 */
public class CoralSensorUpdater extends VirtualSubsystem {
  private final Feeder feeder;
  private final Claw claw;

  public CoralSensorUpdater(Feeder feeder, Claw claw) {
    this.feeder = feeder;
    this.claw = claw;
  }

  @Override
  public void periodic() {
    CoralStateTracker.updateBackFeeder(feeder.isCoralInFeeder());
    CoralStateTracker.updateFrontFeeder(feeder.isCoralInFrontFeeder());
    CoralStateTracker.updateFirstEndEffector(claw.isCoralAtFirstSensor());
    CoralStateTracker.updateSecondEndEffector(claw.isCoralAtSecondSensor());
  }
}
