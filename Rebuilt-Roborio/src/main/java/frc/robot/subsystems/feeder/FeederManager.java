package frc.robot.subsystems.feeder;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.util.MagicVirtualSubsystem;
import frc.robot.RobotContainer;
import frc.robot.subsystems.feeder.FeederConstants.FeederState;
import frc.robot.subsystems.shooter.ShooterManager;
import org.littletonrobotics.junction.Logger;

public class FeederManager extends MagicVirtualSubsystem {
    private Feeder feeder;
    private ShooterManager shooter;
    private FeederState feederState = FeederState.IDLE;

    public FeederManager(RobotContainer container) {
        this.feeder = container.getFeeder();
        this.shooter = container.getShooterManager();

        if (feeder.isEnabled()) {
            feeder.setDefaultCommand(feederDefault());
        }
        if (feeder.isDisabled()) {
            setDisabled(true);
        }
    }

    @Override
    public void periodic() {
        Logger.recordOutput("Feeder/feederState", feederState);
    }

    @Override
    public void simulationPeriodic() {}

    public void setFeederState(FeederState state) {
        feederState = state;
    }

    public Command startFeederShoot() {
        return Commands.runOnce(() -> setFeederState(FeederState.FEEDING));
    }

    public Command revFeederShoot() {
        return Commands.runOnce(() -> setFeederState(FeederState.REVERSE));
    }

    public Command stopFeederShoot() {
        return Commands.runOnce(() -> setFeederState(FeederState.IDLE));
    }

    public FeederState getFeederState() {
        return feederState;
    }

    public Command feederDefault() {
        return Commands.run(
                () -> {
                    switch (feederState) {
                        case IDLE:
                            if (shooter.isShooting()) {
                                setFeederState(FeederState.FEEDING);
                            }
                            break;
                        case FEEDING:
                            if (!shooter.isShooting()) {
                                setFeederState(FeederState.IDLE);
                            }
                            break;
                        default:
                            break;
                    }
                    switch (feederState) {
                        case IDLE:
                            feeder.feederSTOP();
                            break;
                        case FEEDING:
                            feeder.feederUP();
                            break;
                        case REVERSE:
                            feeder.feederDOWN();
                            break;
                        default:
                            feeder.feederSTOP();
                    }
                },
                feeder);
    }
}
