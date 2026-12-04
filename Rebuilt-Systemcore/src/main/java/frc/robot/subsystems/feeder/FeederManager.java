package frc.robot.subsystems.feeder;

import frc.lib.util.MagicVirtualSubsystem;
import frc.robot.RobotContainer;
import frc.robot.subsystems.feeder.FeederConstants.FeederState;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;

public class FeederManager extends MagicVirtualSubsystem {
  private Feeder feeder;
  private final BooleanSupplier isShooting;
  private FeederState feederState = FeederState.IDLE;

  public FeederManager(RobotContainer container) {
    this(container.getFeeder(), container.getShooterManager()::isShooting);
  }

  FeederManager(Feeder feeder, BooleanSupplier isShooting) {
    this.feeder = feeder;
    this.isShooting = isShooting;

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
    return Commands.runOnce(this::stopFeeder);
  }

  public void stopFeeder() {
    setFeederState(FeederState.IDLE);
    feeder.feederSTOP();
  }

  public FeederState getFeederState() {
    return feederState;
  }

  public Command feederDefault() {
    return Commands.runEnd(
        () -> {
          switch (feederState) {
            case IDLE:
              if (isShooting.getAsBoolean()) {
                setFeederState(FeederState.FEEDING);
              }
              break;
            case FEEDING:
              if (!isShooting.getAsBoolean()) {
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
        feeder::feederSTOP,
        feeder);
  }
}
