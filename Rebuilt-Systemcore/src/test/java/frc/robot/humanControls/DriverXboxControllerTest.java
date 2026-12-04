package frc.robot.humanControls;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.humanControls.DriverXboxController.Layout;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.GenericHID.HIDType;
import org.wpilib.driverstation.POVDirection;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.GenericHIDSim;

class DriverXboxControllerTest {
  private DriverXboxController controller;
  private GenericHIDSim sim;

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  private void setUp(Layout layout) {
    DriverStationSim.resetData();
    controller = new DriverXboxController(0, layout);
    sim = new GenericHIDSim(0);
    sim.setGamepadType(HIDType.XBOX_ONE);
    sim.setAxesAvailable(0x3F);
    sim.setButtonsAvailable(layout == Layout.NI_DS ? 0x3FFL : 0x7FFFL);
    sim.setPOVsAvailable(layout == Layout.NI_DS ? 1 : 0);
    sim.notifyNewData();
  }

  @AfterEach
  void cleanUp() {
    DriverStationSim.resetData();
    DriverStationSim.notifyNewData();
  }

  @ParameterizedTest
  @EnumSource(Layout.class)
  void axesPreserveOriginalValuesWithoutAnExtraDeadband(Layout layout) {
    setUp(layout);
    // Literal DS indices deliberately avoid the generated XboxControllerSim mapping constants.
    int[] axes =
        layout == Layout.NI_DS ? new int[] {0, 1, 4, 5, 2, 3} : new int[] {0, 1, 2, 3, 4, 5};
    double[] values = {-0.04, 0.07, -0.09, 0.4, 0.006, 0.19};
    for (int control = 0; control < axes.length; control++) {
      sim.setRawAxis(axes[control], values[control]);
    }
    sim.notifyNewData();

    assertEquals(values[0], controller.getLeftX(), 1e-6);
    assertEquals(values[1], controller.getLeftY(), 1e-6);
    assertEquals(values[2], controller.getRightX(), 1e-6);
    assertEquals(values[3], controller.getRightY(), 1e-6);
    assertEquals(values[4], controller.getLeftTrigger(), 1e-6);
    assertEquals(values[5], controller.getRightTrigger(), 1e-6);
  }

  @ParameterizedTest
  @EnumSource(Layout.class)
  void buttonsActivateOnlyTheirOriginalBoundControl(Layout layout) {
    setUp(layout);
    Trigger[] controls = {
      controller.a(),
      controller.b(),
      controller.x(),
      controller.y(),
      controller.leftBumper(),
      controller.rightBumper()
    };
    int[] indices =
        layout == Layout.NI_DS ? new int[] {0, 1, 2, 3, 4, 5} : new int[] {0, 1, 2, 3, 9, 10};
    int buttonCount = layout == Layout.NI_DS ? 10 : 15;
    for (int pressed = 0; pressed < buttonCount; pressed++) {
      sim.setRawButton(pressed, true);
      sim.notifyNewData();
      for (int candidate = 0; candidate < controls.length; candidate++) {
        assertEquals(
            pressed == indices[candidate],
            controls[candidate].getAsBoolean(),
            "Pressed raw button " + pressed + ", checked control " + candidate);
      }
      sim.setRawButton(pressed, false);
      sim.notifyNewData();
      for (Trigger control : controls) {
        assertFalse(control.getAsBoolean());
      }
    }
  }

  @ParameterizedTest
  @EnumSource(Layout.class)
  void neitherStickActivatesEjectOrBoxTriggers(Layout layout) {
    setUp(layout);
    int rightX = layout == Layout.NI_DS ? 4 : 2;
    int rightY = layout == Layout.NI_DS ? 5 : 3;
    for (int axis : new int[] {0, 1, rightX, rightY}) {
      for (double value : new double[] {-1.0, 1.0}) {
        sim.setRawAxis(axis, value);
        sim.notifyNewData();
        assertFalse(controller.leftTrigger(0.2).getAsBoolean());
        assertFalse(controller.rightTrigger(0.2).getAsBoolean());
        assertEquals(axis == 0 ? value : 0, controller.getLeftX());
        assertEquals(axis == 1 ? value : 0, controller.getLeftY());
        assertEquals(axis == rightX ? value : 0, controller.getRightX());
        assertEquals(axis == rightY ? value : 0, controller.getRightY());
      }
      sim.setRawAxis(axis, 0.0);
      sim.notifyNewData();
    }
  }

  @ParameterizedTest
  @EnumSource(Layout.class)
  void triggersUseOriginalRawThresholdAndDoNotDriveRobot(Layout layout) {
    setUp(layout);
    int leftTrigger = layout == Layout.NI_DS ? 2 : 4;
    int rightTrigger = layout == Layout.NI_DS ? 3 : 5;
    for (int axis : new int[] {leftTrigger, rightTrigger}) {
      sim.setRawAxis(axis, 0.199);
      sim.notifyNewData();
      assertFalse(controller.leftTrigger(0.2).getAsBoolean());
      assertFalse(controller.rightTrigger(0.2).getAsBoolean());

      // 0.201 catches accidentally applying the FIRST DS 1% getter deadband to the threshold.
      sim.setRawAxis(axis, 0.201);
      sim.notifyNewData();
      assertEquals(axis == leftTrigger, controller.leftTrigger(0.2).getAsBoolean());
      assertEquals(axis == rightTrigger, controller.rightTrigger(0.2).getAsBoolean());
      assertEquals(0.0, controller.getLeftX());
      assertEquals(0.0, controller.getLeftY());
      assertEquals(0.0, controller.getRightX());
      assertEquals(0.0, controller.getRightY());

      sim.setRawAxis(axis, 0.0);
      sim.notifyNewData();
      assertFalse(controller.leftTrigger(0.2).getAsBoolean());
      assertFalse(controller.rightTrigger(0.2).getAsBoolean());
    }
  }

  @ParameterizedTest
  @EnumSource(Layout.class)
  void headingModeMatchesOriginalPovUpIncludingDiagonalTransitions(Layout layout) {
    setUp(layout);
    Trigger upOnly = controller.dpadUpOnly();
    // For every POV direction, leave straight up and then return to it.
    for (POVDirection direction : POVDirection.values()) {
      setDpad(layout, POVDirection.UP);
      assertTrue(upOnly.getAsBoolean());
      setDpad(layout, direction);
      assertEquals(direction == POVDirection.UP, upOnly.getAsBoolean());
    }
    setDpad(layout, POVDirection.CENTER);
    assertFalse(upOnly.getAsBoolean());
  }

  private void setDpad(Layout layout, POVDirection direction) {
    if (layout == Layout.NI_DS) {
      sim.setPOV(direction);
    } else {
      sim.setRawButton(11, (direction.value & 1) != 0);
      sim.setRawButton(12, (direction.value & 4) != 0);
      sim.setRawButton(13, (direction.value & 8) != 0);
      sim.setRawButton(14, (direction.value & 2) != 0);
    }
    sim.notifyNewData();
  }

  @ParameterizedTest
  @EnumSource(Layout.class)
  void existingBindingsFollowLayoutChangesWhileDisabled(Layout initialLayout) {
    setUp(initialLayout);
    // Both input representations are present so only the selected layout determines the result.
    sim.setButtonsAvailable(0x7FFFL);
    sim.setPOVsAvailable(1);
    sim.setRawButton(4, true); // NI left bumper, FIRST View.
    sim.setRawAxis(2, 0.75); // NI left trigger, FIRST right X.
    sim.setPOV(POVDirection.UP); // NI D-pad only.
    sim.notifyNewData();

    Trigger bumper = controller.leftBumper();
    Trigger eject = controller.leftTrigger(0.2);
    Trigger heading = controller.dpadUpOnly();
    assertTrue(RobotState.isDisabled());
    for (Layout layout : new Layout[] {Layout.FIRST_DS, Layout.NI_DS, Layout.FIRST_DS}) {
      controller.updateLayout(layout);
      assertEquals(layout, controller.getLayout());
      assertEquals(layout == Layout.NI_DS, bumper.getAsBoolean());
      assertEquals(layout == Layout.NI_DS, eject.getAsBoolean());
      assertEquals(layout == Layout.NI_DS, heading.getAsBoolean());
      assertEquals(layout == Layout.FIRST_DS ? 0.75 : 0.0, controller.getRightX());
    }
  }

  @Test
  void layoutChoiceIsDeferredUntilDisabled() {
    setUp(Layout.FIRST_DS);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    sim.notifyNewData();
    assertTrue(RobotState.isEnabled());

    controller.updateLayout(Layout.NI_DS);
    assertEquals(Layout.FIRST_DS, controller.getLayout());

    DriverStationSim.setEnabled(false);
    sim.notifyNewData();
    controller.updateLayout(Layout.NI_DS);
    assertEquals(Layout.NI_DS, controller.getLayout());
    controller.updateLayout(null);
    assertEquals(Layout.NI_DS, controller.getLayout());
  }
}
