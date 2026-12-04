package frc.lib.util;

import static org.wpilib.units.Units.Seconds;

import java.util.stream.Stream;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.littletonrobotics.junction.networktables.LoggedNetworkInput;
import org.wpilib.networktables.BooleanSubscriber;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.units.Units;

public class LoggedNetworkButton extends LoggedNetworkInput {
  private final String key;
  private final BooleanSubscriber subscriber;
  private final boolean defaultValue;
  private boolean value;

  private final LoggableInputs inputs =
      new LoggableInputs() {
        public void toLog(LogTable table) {
          table.put(key, value);
        }

        public void fromLog(LogTable table) {
          value = table.get(key, defaultValue);
        }
      };

  public LoggedNetworkButton(String key) {
    this(key, false);
  }

  public LoggedNetworkButton(String key, boolean defaultValue) {
    this.key = key;
    this.defaultValue = defaultValue;
    this.value = defaultValue;
    this.subscriber =
        NetworkTableInstance.getDefault()
            .getBooleanTopic("/Dashboard/" + key)
            .subscribe(
                defaultValue,
                PubSubOption.periodic(Units.Milliseconds.of(20).in(Seconds)),
                new PubSubOption.SendAll(true));
    periodic();
    Logger.registerDashboardInput(this);
  }

  public boolean get() {
    return value;
  }

  @Override
  public void periodic() {
    if (!Logger.hasReplaySource()) {
      // If a button is pressed and released in a single loop, treat it as if it was pressed this
      // loop
      var values = subscriber.readQueue();
      value = values.length > 0 ? Stream.of(values).anyMatch(val -> val.value) : subscriber.get();
    }

    Logger.processInputs(prefix, inputs);
  }
}
