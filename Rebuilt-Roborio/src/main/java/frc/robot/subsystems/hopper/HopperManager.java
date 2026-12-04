package frc.robot.subsystems.hopper;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.util.MagicVirtualSubsystem;
import frc.robot.RobotContainer;
import frc.robot.subsystems.hopper.HopperConstants.HopperState;
import org.littletonrobotics.junction.Logger;

public class HopperManager extends MagicVirtualSubsystem {
    private Hopper hopper;
    private HopperState hopperState = HopperState.IDLE;

    public HopperManager(RobotContainer container) {
        this.hopper = container.getHopper();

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
        return Commands.run(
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
                hopper);
    }

    public void setHopperState(HopperState state) {
        hopperState = state;
    }

    public HopperState getHopperState() {
        return hopperState;
    }

    public Command runHopper() {
        return Commands.runOnce(() -> setHopperState(HopperState.FEEDING));
    }

    public Command reverseHopper() {
        return Commands.runOnce(() -> setHopperState(HopperState.REVERSE));
    }

    public Command stopHopper() {
        return Commands.runOnce(() -> setHopperState(HopperState.IDLE));
    }
}
