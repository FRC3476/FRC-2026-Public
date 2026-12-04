package frc.robot.subsystems.shooter;

import org.wpilib.hardware.discrete.DigitalInput;

/**
 * Reads the hood sensor from a SystemCore Smart I/O channel. The logged value is the raw input
 * level. These ports use pull-downs, so a floating signal reads low; high does not by itself mean
 * the switch is pressed.
 */
public class HoodSensorIOHardware implements HoodSensorIO {
  private final DigitalInput input;

  public HoodSensorIOHardware(int channel) {
    input = new DigitalInput(channel);
  }

  @Override
  public void updateInputs(HoodSensorIOInputs inputs) {
    inputs.isHigh = input.get();
  }
}
