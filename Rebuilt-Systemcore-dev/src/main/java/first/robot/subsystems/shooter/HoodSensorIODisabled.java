package first.robot.subsystems.shooter;

/** Leaves the hood sensor low for simulation, replay, and a disabled hood. */
public class HoodSensorIODisabled implements HoodSensorIO {
  @Override
  public void updateInputs(HoodSensorIOInputs inputs) {}
}
