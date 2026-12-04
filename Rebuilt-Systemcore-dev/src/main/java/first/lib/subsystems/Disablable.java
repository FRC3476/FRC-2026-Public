package first.lib.subsystems;

public interface Disablable {
  public boolean isDisabled();

  public boolean isEnabled();

  public void setDisabled(boolean disabled);
}
