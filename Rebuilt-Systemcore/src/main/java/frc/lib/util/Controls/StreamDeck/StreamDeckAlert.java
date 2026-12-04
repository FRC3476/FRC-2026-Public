package frc.lib.util.Controls.StreamDeck;

import java.util.ArrayList;
import java.util.List;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;

public class StreamDeckAlert {
  private static DashboardAlerts mDashboardAlerts = null;

  private AlertType mType;
  private String mMessage;
  private boolean mEnabled;
  private long mLastEnabledTimestamp;
  private boolean mLogResolution;

  public static StreamDeckAlert info(String message) {
    return new StreamDeckAlert(AlertType.INFO, message);
  }

  public static StreamDeckAlert warning(String message) {
    return new StreamDeckAlert(AlertType.WARNING, message);
  }

  public static StreamDeckAlert error(String message) {
    return new StreamDeckAlert(AlertType.ERROR, message);
  }

  StreamDeckAlert(AlertType type, String message) {
    mType = type;
    mMessage = message;
    mLogResolution = type != AlertType.INFO;

    synchronized (StreamDeckAlert.class) {
      if (mDashboardAlerts == null) {
        mDashboardAlerts = new DashboardAlerts();
      }
    }

    mDashboardAlerts.add(this);
  }

  public StreamDeckAlert withResolutionLogging(boolean shouldLogResolution) {
    mLogResolution = shouldLogResolution;
    return this;
  }

  public void setMessage(String message) {
    if (message.equals(mMessage)) {
      return;
    }

    mMessage = message;

    if (mEnabled) {
      logToConsole();
      mDashboardAlerts.invalidateCache();
    }
  }

  public void setEnabled(boolean enabled) {
    if (enabled == mEnabled) {
      return;
    }

    mEnabled = enabled;
    mDashboardAlerts.invalidateCache();

    if (enabled) {
      logToConsole();
    } else if (mLogResolution) {
      System.out.println("INFO: [RESOLVED] " + mMessage);
    }
  }

  public void enable() {
    setEnabled(true);
  }

  public void disable() {
    setEnabled(false);
  }

  private void logToConsole() {
    switch (mType) {
      case INFO:
        System.out.println("INFO: " + mMessage);
        break;
      case WARNING:
        DriverStationErrors.reportWarning(mMessage, false);
        break;
      case ERROR:
        DriverStationErrors.reportError(mMessage, false);
        break;
    }
  }

  private static class DashboardAlerts {
    private final List<StreamDeckAlert> mAlerts = new ArrayList<>();
    private String[] mInfoMessages = new String[] {};
    private String[] mWarningMessages = new String[] {};
    private String[] mErrorMessages = new String[] {};
    private boolean mCacheValid = true;

    private void add(StreamDeckAlert alert) {
      mAlerts.add(alert);
    }

    private void invalidateCache() {
      mCacheValid = false;
      publish();
    }

    private final NetworkTable table =
        NetworkTableInstance.getDefault().getTable("SmartDashboard/Alerts");

    private DashboardAlerts() {
      table.getEntry(".type").setString("Alerts");
      publish();
    }

    private void publish() {
      table.getEntry("infos").setStringArray(getCachedMessages(AlertType.INFO));
      table.getEntry("warnings").setStringArray(getCachedMessages(AlertType.WARNING));
      table.getEntry("errors").setStringArray(getCachedMessages(AlertType.ERROR));
    }

    private String[] getCachedMessages(AlertType alertType) {
      updateCache();
      switch (alertType) {
        case INFO:
          return mInfoMessages;
        case WARNING:
          return mWarningMessages;
        case ERROR:
          return mErrorMessages;
        default:
          return new String[] {};
      }
    }

    private void updateCache() {
      if (mCacheValid) {
        return;
      }

      mInfoMessages = getMessages(AlertType.INFO);
      mWarningMessages = getMessages(AlertType.WARNING);
      mErrorMessages = getMessages(AlertType.ERROR);

      mCacheValid = true;
    }

    private String[] getMessages(AlertType type) {
      return mAlerts.stream()
          .filter(alert -> alert.mType == type && alert.mEnabled)
          .sorted(
              (alert1, alert2) ->
                  (int) (alert1.mLastEnabledTimestamp - alert2.mLastEnabledTimestamp))
          .map(alert -> alert.mMessage)
          .toArray(String[]::new);
    }
  }

  public static enum AlertType {
    INFO,
    WARNING,
    ERROR
  }
}
