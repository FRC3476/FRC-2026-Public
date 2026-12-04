package first.config;

public enum RobotIdentity {
  SANDSPIT2("01:23:45:67:89:AB", "TODO-SERIAL-1"), // TODO: update both
  ROBOT2("FE:DC:BA:98:76:54", "TODO-SERIAL-2"); // TODO: update both

  private final String macString;
  private final String serialNumber;

  RobotIdentity(String macString, String serialNumber) {
    this.macString = macString;
    this.serialNumber = serialNumber;
  }

  public String getMac() {
    return macString;
  }

  public String getSerialNumber() {
    return serialNumber;
  }

  public static final RobotIdentity SIM_ROBOT_IDENTITY = SANDSPIT2; // TODO: update
  public static final RobotIdentity UNIDENTIFIED_FALLBACK_IDENTITY = SANDSPIT2; // TODO: update
}
