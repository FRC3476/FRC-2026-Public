package frc.robot.humanControls;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.button.CommandGenericHID;
import org.wpilib.command2.button.CommandNiDsXboxController;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.RobotState;

/**
 * Physical Xbox controls with an explicit Driver Station layout and the original input response.
 */
public final class DriverXboxController {
  public enum Layout {
    NI_DS,
    FIRST_DS
  }

  private Layout layout;
  private final CommandNiDsXboxController ni;
  private final CommandXboxController first;

  public DriverXboxController(int port, Layout layout) {
    this.layout = java.util.Objects.requireNonNull(layout);
    ni = new CommandNiDsXboxController(port);
    first = new CommandXboxController(port);

    // Drive applies the original deadbands and response curves. Keep the controller values raw,
    // as they were with the NI Xbox wrapper, so we do not apply a second deadband/rescaling.
    var xbox = first.getController();
    xbox.setLeftXDeadband(0.0);
    xbox.setLeftYDeadband(0.0);
    xbox.setRightXDeadband(0.0);
    xbox.setRightYDeadband(0.0);
    xbox.setLeftTriggerDeadband(0.0);
    xbox.setRightTriggerDeadband(0.0);
  }

  public CommandGenericHID getHID() {
    return first.getHID(); // Both wrappers use the same cached HID at the same DS slot.
  }

  /** Apply a dashboard choice only while disabled; existing bindings read the active layout. */
  public void updateLayout(Layout requestedLayout) {
    if (requestedLayout != null && RobotState.isDisabled()) {
      layout = requestedLayout;
    }
    Logger.recordOutput(
        "Controls/Driver/RequestedLayout",
        requestedLayout == null ? layout.name() : requestedLayout.name());
  }

  public Layout getLayout() {
    return layout;
  }

  private Trigger select(Trigger niTrigger, Trigger firstTrigger) {
    return new Trigger(
        () -> layout == Layout.NI_DS ? niTrigger.getAsBoolean() : firstTrigger.getAsBoolean());
  }

  public double getLeftX() {
    return layout == Layout.NI_DS ? ni.getLeftX() : first.getLeftX();
  }

  public double getLeftY() {
    return layout == Layout.NI_DS ? ni.getLeftY() : first.getLeftY();
  }

  public double getRightX() {
    return layout == Layout.NI_DS ? ni.getRightX() : first.getRightX();
  }

  public double getRightY() {
    return layout == Layout.NI_DS ? ni.getRightY() : first.getRightY();
  }

  public double getLeftTrigger() {
    return layout == Layout.NI_DS ? ni.getLeftTriggerAxis() : first.getLeftTrigger();
  }

  public double getRightTrigger() {
    return layout == Layout.NI_DS ? ni.getRightTriggerAxis() : first.getRightTrigger();
  }

  public Trigger a() {
    return select(ni.a(), first.a());
  }

  public Trigger b() {
    return select(ni.b(), first.b());
  }

  public Trigger x() {
    return select(ni.x(), first.x());
  }

  public Trigger y() {
    return select(ni.y(), first.y());
  }

  public Trigger leftBumper() {
    return select(ni.leftBumper(), first.leftBumper());
  }

  public Trigger rightBumper() {
    return select(ni.rightBumper(), first.rightBumper());
  }

  public Trigger leftTrigger(double threshold) {
    return select(ni.leftTrigger(threshold), first.leftTrigger(threshold));
  }

  public Trigger rightTrigger(double threshold) {
    return select(ni.rightTrigger(threshold), first.rightTrigger(threshold));
  }

  /** Matches the original povUp() (POV == 0), excluding upward diagonals. */
  public Trigger dpadUpOnly() {
    return select(
        ni.getHID().povUp(),
        first
            .dpadUp()
            .and(first.dpadLeft().negate())
            .and(first.dpadRight().negate())
            .and(first.dpadDown().negate()));
  }

  /** Log the incoming device data and decoded controls, including while the robot is disabled. */
  public void logInputs() {
    var hid = getHID().getHID();
    int axesAvailable = hid.getAxesAvailable();
    double[] rawAxes = new double[Integer.SIZE - Integer.numberOfLeadingZeros(axesAvailable)];
    for (int axis = 0; axis < rawAxes.length; axis++) {
      if ((axesAvailable & (1 << axis)) != 0) {
        rawAxes[axis] = hid.getRawAxis(axis);
      }
    }
    long buttonsAvailable = hid.getButtonsAvailable();
    long rawButtons = 0;
    for (int button = 0; button < Long.SIZE; button++) {
      if ((buttonsAvailable & (1L << button)) != 0 && hid.getRawButton(button)) {
        rawButtons |= 1L << button;
      }
    }

    Logger.recordOutput("Controls/Driver/Layout", layout.name());
    Logger.recordOutput("Controls/Driver/Port", hid.getPort());
    Logger.recordOutput("Controls/Driver/Connected", hid.isConnected());
    Logger.recordOutput("Controls/Driver/DeviceName", hid.getName());
    Logger.recordOutput("Controls/Driver/DeviceType", hid.getGamepadType().name());
    Logger.recordOutput("Controls/Driver/AxesAvailable", axesAvailable);
    Logger.recordOutput("Controls/Driver/RawAxes", rawAxes);
    Logger.recordOutput("Controls/Driver/ButtonsAvailable", buttonsAvailable);
    Logger.recordOutput("Controls/Driver/RawButtons", rawButtons);
    Logger.recordOutput("Controls/Driver/POVsAvailable", hid.getPOVsAvailable());
    Logger.recordOutput(
        "Controls/Driver/POV0",
        (hid.getPOVsAvailable() & 1) != 0 ? hid.getPOV().name() : "UNAVAILABLE");

    boolean connected = hid.isConnected();
    Logger.recordOutput("Controls/Driver/LeftX", connected ? getLeftX() : 0.0);
    Logger.recordOutput("Controls/Driver/LeftY", connected ? getLeftY() : 0.0);
    Logger.recordOutput("Controls/Driver/RightX", connected ? getRightX() : 0.0);
    Logger.recordOutput("Controls/Driver/RightY", connected ? getRightY() : 0.0);
    Logger.recordOutput("Controls/Driver/LeftTrigger", connected ? getLeftTrigger() : 0.0);
    Logger.recordOutput("Controls/Driver/RightTrigger", connected ? getRightTrigger() : 0.0);
  }
}
