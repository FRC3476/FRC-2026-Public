package frc.robot.subsystems.shooter;

import frc.lib.subsystems.MotorIO;
import frc.lib.subsystems.real.ServoMotorSubsystem;
import frc.lib.subsystems.real.ServoMotorSubsystemConfig;
import frc.lib.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.Units;
import org.wpilib.system.Timer;

public class Hood extends ServoMotorSubsystem<MotorIO> {

  private final LoggedTunableNumber hoodVoltageTunable =
      new LoggedTunableNumber(getName() + "/Voltage", 6);
  private final LoggedTunableNumber hoodPositionTunable =
      new LoggedTunableNumber(getName() + "/Position (Deg)", 77);

  private final HoodSensorIO sensorIO;
  private final HoodSensorIOInputsAutoLogged sensorInputs = new HoodSensorIOInputsAutoLogged();

  public Hood(ServoMotorSubsystemConfig config, MotorIO motorIO, HoodSensorIO sensorIO) {
    super(config, motorIO);
    this.sensorIO = sensorIO;
    setDefaultCommand(
        Commands.runOnce(() -> this.setHoodAngle(HoodConstants.kHoodStowedAngleRadians), this));
  }

  public Command hoodVoltageSTOP() {
    return voltageCommand(() -> 0);
  }

  @Override
  public void periodic() {
    super.periodic();
    sensorIO.updateInputs(sensorInputs);
    Logger.processInputs(getName() + "/Sensor", sensorInputs);
    Logger.recordOutput(getName() + "/isAtSetpoint", isAtSetpoint());
  }

  /** Raw Smart I/O level from the last periodic read. True means the signal is high. */
  public boolean isSensorHigh() {
    return sensorInputs.isHigh;
  }

  public boolean isAtSetpoint() {
    return Math.abs(getPositionSetpointUnits() - getPosition())
        < HoodConstants.positionSetpointToleranceRadians;
  }

  public boolean isAtSetpoint(double setpoint) {
    return Math.abs(setpoint - getPosition()) < HoodConstants.positionSetpointToleranceRadians;
  }

  public void setHoodAngle(double angle) {
    setPositionSetpointImpl(angle);
  }

  public Command hoodPositionControl() {
    return positionSetpointCommand(() -> Units.degreesToRadians(hoodPositionTunable.getAsDouble()));
  }

  public Command hoodVoltageUP() {
    return voltageCommand(hoodVoltageTunable);
  }

  public Command hoodVoltageDOWN() {
    return voltageCommand(hoodVoltageTunable.negate());
  }

  public Command hoodVoltageUPIgnoringLimits() {
    return voltageIgnoringLimitsCommand(() -> HoodConstants.zeroHoodVolts);
  }

  public boolean isHoodDown() {
    return MathUtil.isNear(
        HoodConstants.kReverseLimitRads, getPosition(), Units.degreesToRadians(3));
  }

  public Command zeroHoodCommand() {
    return new Command() {
      private final Timer timer = new Timer();
      private final Debouncer stallDebouncer =
          new Debouncer(HoodConstants.stalledDebounceSeconds);
      private boolean homeConfirmed;

      {
        addRequirements(Hood.this);
        setName("Zeroing Hood");
      }

      @Override
      public void initialize() {
        // Trigger bindings reuse this command. Idle time and a previous stall must never count
        // toward confirmation on the next attempt, including the first attempt after startup.
        homeConfirmed = false;
        stallDebouncer.calculate(false);
        timer.restart();
        Logger.recordOutput(Hood.this.getName() + "/Homing/Result", "Running");
        setVoltageIgnoringLimitsImpl(HoodConstants.zeroHoodVolts);
      }

      @Override
      public void execute() {
        if (timer.hasElapsed(HoodConstants.zeroHoodDeadlineSeconds)) return;
        setVoltageIgnoringLimitsImpl(HoodConstants.zeroHoodVolts);
        // Ignore holding current and acceleration immediately after leaving position control.
        // Keep feeding false during this interval so it cannot accumulate debounce time.
        homeConfirmed =
            stallDebouncer.calculate(
                timer.hasElapsed(HoodConstants.zeroHoodStartupSeconds)
                    && Hood.this.isMotorStalled(
                        HoodConstants.stalledCurrentLimitAmps,
                        HoodConstants.stalledVelocityLimitRadiansPerSecond));
      }

      @Override
      public boolean isFinished() {
        return homeConfirmed || timer.hasElapsed(HoodConstants.zeroHoodDeadlineSeconds);
      }

      @Override
      public void end(boolean interrupted) {
        timer.stop();
        setVoltageImpl(0.0); // Restore a normal request that honors software limits on every exit.
        String result = interrupted ? "Interrupted" : "TimedOut";
        if (!interrupted && homeConfirmed) {
          Logger.recordOutput(
              Hood.this.getName() + "/Homing/PositionBeforeZeroRadians", getPosition());
          setCurrentPosition(HoodConstants.kReverseLimitRads);
          setHoodAngle(HoodConstants.kHoodStowedAngleRadians);
          result = "Homed";
        }
        Logger.recordOutput(Hood.this.getName() + "/Homing/Result", result);
        Logger.recordOutput(Hood.this.getName() + "/Homing/ElapsedSeconds", timer.get());
      }
    };
  }

  public Command setHoodZeroCommand() {
    return Commands.runOnce(
        () -> {
          setCurrentPosition(HoodConstants.kReverseLimitRads);
        },
        this);
  }

  @Override
  public LoggedTunableNumber[] getTunables() {
    return new LoggedTunableNumber[] {hoodVoltageTunable, hoodPositionTunable};
  }
}
