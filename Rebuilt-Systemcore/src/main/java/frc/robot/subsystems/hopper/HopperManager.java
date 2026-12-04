package frc.robot.subsystems.hopper;

import frc.lib.util.MagicVirtualSubsystem;
import frc.robot.RobotContainer;
import frc.robot.subsystems.hopper.HopperConstants.HopperState;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;

public class HopperManager extends MagicVirtualSubsystem {
  private Hopper hopper;
  private HopperState hopperState = HopperState.IDLE;

  public HopperManager(RobotContainer container) {
    this(container.getHopper());
  }

  HopperManager(Hopper hopper) {
    this.hopper = hopper;

    // Mark manager as disabled if subsystem are disabled
    if (hopper.isDisabled()) {
      setDisabled(true);
    }

    hopper.setDefaultCommand(hopperDefault());
  }

  @Override
  public void periodic() {
    Logger.recordOutput("Hopper/HopperState", hopperState);
  }

  @Override
  public void simulationPeriodic() {}

  public Command hopperDefault() {
    return Commands.runEnd(
        () -> {
          // Check right feeder state updates
          switch (hopperState) {
            case FEEDING:
              // if (hopper.isMotorStalled(100, 0.001)) {
              //     setHopperState(HopperState.JAMMED);
              // }
              break;
            case JAMMED:
              // if (!hopper.isMotorStalled(100, 0.001)) {
              //     setHopperState(HopperState.FEEDING);
              // }
              break;
            default:
              break;
          }
          // set motor voltages
          switch (hopperState) {
            case IDLE:
              hopper.hopperSTOPFunction();
              break;
            case FEEDING:
              hopper.hopperSTARTFunction();
              break;
            case REVERSE:
              hopper.hopperREVFunction();
              break;
            case JAMMED:
              hopper.hopperREVFunction();
              break;
            default:
              hopper.hopperSTOPFunction();
          }
        },
        hopper::hopperSTOPFunction,
        hopper);
  }

  public void setHopperState(HopperState state) {
    hopperState = state;
  }

  public HopperState getHopperState() {
    return hopperState;
  }

  public Command runHopper() {
    // Keep this command active so an enclosing readiness gate can stop feeding on a speed dip.
    return Commands.startEnd(
        () -> setHopperState(HopperState.FEEDING),
        () -> setHopperState(HopperState.IDLE));
  }

  public Command reverseHopper() {
    return Commands.runOnce(() -> setHopperState(HopperState.REVERSE));
  }

  /** Preserves reverse/wait/stop timing while also clearing reverse on cancellation. */
  public Command reverseHopperFor(double seconds) {
    return Commands.sequence(reverseHopper(), Commands.waitSeconds(seconds), stopHopper())
        .handleInterrupt(() -> setHopperState(HopperState.IDLE));
  }

  public Command stopHopper() {
    return Commands.runOnce(() -> setHopperState(HopperState.IDLE));
  }
}
