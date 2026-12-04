package first.lib.subsystems;

import org.wpilib.command2.SubsystemBase;

class BaseSubsystem extends SubsystemBase implements Disablable {

  protected boolean disabled = false;

  BaseSubsystem(String name, boolean disabled) {
    super(name);
    this.disabled = disabled;
  }

  public boolean isDisabled() {
    return disabled;
  }

  public boolean isEnabled() {
    return !disabled;
  }

  public void setDisabled(boolean disabled) {
    this.disabled = disabled;
    if (disabled) {
      removeDefaultCommand();
    }
  }
}
