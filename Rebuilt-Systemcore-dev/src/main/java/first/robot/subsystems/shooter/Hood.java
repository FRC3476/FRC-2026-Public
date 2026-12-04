package first.robot.subsystems.shooter;

import java.util.Arrays;
import java.util.stream.Stream;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.Units;
import org.wpilib.system.Timer;

import first.lib.subsystems.GenericSubsystem;
import first.lib.subsystems.config.GenericSubsystemConfig;
import first.lib.subsystems.io.base.MotorIO;
import first.lib.util.LoggedTunableNumber;
import first.robot.RobotContainer;

public class Hood extends GenericSubsystem<MotorIO> {

  private final LoggedTunableNumber hoodVoltageTunable = new LoggedTunableNumber(getName() + "/Voltage", 6);
  private final LoggedTunableNumber hoodPositionTunable = new LoggedTunableNumber(getName() + "/Position (Deg)", 77);

  private final HoodSensorIO sensorIO;
  private final HoodSensorIOInputsAutoLogged sensorInputs = new HoodSensorIOInputsAutoLogged();

  public Hood(RobotContainer container, GenericSubsystemConfig config, boolean disabled, HoodSensorIO sensorIO) {
    super(config, disabled);
    this.sensorIO = sensorIO;
    setDefaultCommand(positionSetpointCommand(() -> container.getShooterManager().getHoodTarget()));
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

  public boolean isAtSetpoint() {
    return Math.abs(getPositionSetpointUnits() - getPosition()) < HoodConstants.TOLERANCE_RADIANS;
  }

  public void setHoodAngle(double angle) {
    setPositionSetpointImpl(angle);
  }

  public Command manualPosition() {
    return positionSetpointCommand(() -> Units.degreesToRadians(hoodPositionTunable.getAsDouble()));
  }

  public Command upVoltage() {
    return voltageCommand(hoodVoltageTunable);
  }

  public Command downVoltage() {
    return voltageCommand(hoodVoltageTunable.negate());
  }

  public boolean isHoodDown() {
    return MathUtil.isNear(HoodConstants.REVERSE_LIMIT_RADS, getPosition(), Units.degreesToRadians(3));
  }

  public Command zeroHoodCommand() {
    return new Command() {
      private final Timer timer = new Timer();
      private final Debouncer stallDebouncer = new Debouncer(HoodConstants.STALLED_DEBOUNCE_SECONDS);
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
        setVoltageIgnoringLimitsImpl(HoodConstants.ZEROING_VOLTS);
      }

      @Override
      public void execute() {
        if (timer.hasElapsed(HoodConstants.ZERO_DEADLINE_SECONDS))
          return;
        setVoltageIgnoringLimitsImpl(HoodConstants.ZEROING_VOLTS);
        // Ignore holding current and acceleration immediately after leaving position control.
        // Keep feeding false during this interval so it cannot accumulate debounce time.
        homeConfirmed = stallDebouncer.calculate(timer.hasElapsed(HoodConstants.ZERO_STARTUP_SECONDS) && Hood.this
            .isMotorStalled(HoodConstants.STALLED_AMPS, HoodConstants.STALLED_VELOCITY_RADPS));
      }

      @Override
      public boolean isFinished() {
        return homeConfirmed || timer.hasElapsed(HoodConstants.ZERO_DEADLINE_SECONDS);
      }

      @Override
      public void end(boolean interrupted) {
        timer.stop();
        setVoltageImpl(0.0); // Restore a normal request that honors software limits on every exit.
        String result = interrupted ? "Interrupted" : "TimedOut";
        if (!interrupted && homeConfirmed) {
          Logger.recordOutput(Hood.this.getName() + "/Homing/PositionBeforeZeroRadians", getPosition());
          setCurrentPosition(HoodConstants.REVERSE_LIMIT_RADS);
          setPositionSetpointImpl(HoodConstants.STOWED_ANGLE_RADIANS);
          result = "Homed";
        }
        Logger.recordOutput(Hood.this.getName() + "/Homing/Result", result);
        Logger.recordOutput(Hood.this.getName() + "/Homing/ElapsedSeconds", timer.get());
      }
    };
  }

  public Command setHoodZeroCommand() {
    return Commands.runOnce(() -> {
      setCurrentPosition(HoodConstants.REVERSE_LIMIT_RADS);
    }, this);
  }

  @Override
  public LoggedTunableNumber[] getTunables() {
    return Stream
        .concat(Arrays.stream(super.getTunables()),
            Arrays.stream(new LoggedTunableNumber[] {hoodVoltageTunable, hoodPositionTunable}))
        .toArray(LoggedTunableNumber[]::new);
  }
}
