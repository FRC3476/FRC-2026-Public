package first.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLog;

/** Hood digital sensor on a SystemCore Smart I/O port. */
public interface HoodSensorIO {
  @AutoLog
  class HoodSensorIOInputs {
    /** Raw {@code DigitalInput.get()} level. True means the signal is high. */
    public boolean isHigh = false;
  }

  default void updateInputs(HoodSensorIOInputs inputs) {}
}
