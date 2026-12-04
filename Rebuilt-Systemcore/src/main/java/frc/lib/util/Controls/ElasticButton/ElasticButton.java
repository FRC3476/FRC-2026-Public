package frc.lib.util.Controls.ElasticButton;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.button.Trigger;
import org.wpilib.networktables.NetworkTableEntry;

public class ElasticButton {

  private String key;
  private boolean defaultValue;
  private Trigger trigger;
  private NetworkTableEntry entry;

  public ElasticButton(ElasticTab parent, String key, boolean defaultValue) {
    this.key = key;
    this.defaultValue = defaultValue;
    entry = parent.getTable().getEntry(key);
    entry.setBoolean(defaultValue);
    trigger = new Trigger(() -> entry.getBoolean(defaultValue));
  }

  public String getKey() {
    return key;
  }

  public boolean getDefaultValue() {
    return defaultValue;
  }

  public void setFalse() {
    entry.setBoolean(false);
  }

  public Trigger getTrigger() {
    return trigger;
  }

  public void setupWhileHeldCommand(Command commandWhileHeld) {
    setupWhileHeldCommand(commandWhileHeld, Commands.none());
  }

  public void setupWhileHeldCommand(Command commandWhileHeld, Command commandOnFalse) {
    trigger.whileTrue(commandWhileHeld);
    trigger.onFalse(commandOnFalse);
  }

  public void setupOnPressCommand(Command command) {
    trigger.onTrue(
        command
            .alongWith(new InstantCommand(() -> entry.setBoolean(false)))
            .withName(command.getName()));
  }

  public void setupOnPressCommandIgnoringDisabled(Command command) {
    trigger.onTrue(
        command
            .alongWith(new InstantCommand(() -> entry.setBoolean(false)))
            .ignoringDisable(true)
            .withName(command.getName()));
  }
}
