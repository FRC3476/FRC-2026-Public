package first.robot.subsystems.shooter;

import java.util.Arrays;
import java.util.function.DoubleSupplier;
import java.util.stream.Stream;
import org.littletonrobotics.junction.AutoLogOutput;
import org.wpilib.command2.Command;

import first.lib.subsystems.GenericSubsystem;
import first.lib.subsystems.config.GenericSubsystemConfig;
import first.lib.subsystems.io.base.MotorIO;
import first.lib.util.LoggedTunableNumber;
import first.robot.RobotContainer;

public class Shooter extends GenericSubsystem<MotorIO> {

  private final LoggedTunableNumber shooterVelocityTunable = new LoggedTunableNumber(getName() + "/Velocity (RPM)",
      0.0);

  private RobotContainer container;

  public Shooter(RobotContainer container, GenericSubsystemConfig config, boolean disabled) {
    super(config, disabled);
    this.container = container;
    setDefaultCommand(forward(() -> container.getShooterManager().getShooterTarget()));
  }

  public Command forward(DoubleSupplier velocity) {
    return setTorqueCurrentFOCVelocity(velocity);
  }

  public Command stop() {
    return voltageCommand(() -> 0);
  }

  /** Ordinary shooting, passing, LUT tuning, and prespin use torque-current FOC velocity. */
  public void setShooterVelocity(DoubleSupplier velocity) {
    setTorqueCurrentFOCVelocityImpl(velocity.getAsDouble(), 0);
  }

  @AutoLogOutput(key = "Shooter/isAtSetpoint")
  public boolean isAtSetpoint() {
    return Math.abs(getVelocitySetpointUnitsPerSecond() - getVelocity()) < (container.getShooterManager().isPassing()
        ? (ShooterConstants.PASSING_VELOCITY_TOLERANCE)
        : ShooterConstants.SHOOTING_VELOCITY_TOLERANCE);
  }

  public Command shooterON() {
    return setTorqueCurrentFOCVelocity(shooterVelocityTunable);
  }

  @Override
  public LoggedTunableNumber[] getTunables() {
    return Stream
        .concat(Arrays.stream(super.getTunables()), Arrays.stream(new LoggedTunableNumber[] {shooterVelocityTunable}))
        .toArray(LoggedTunableNumber[]::new);
  }
}
