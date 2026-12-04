package first.lib.subsystems;

import first.lib.subsystems.inputs.CanCoderInputsAutoLogged;

import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;

import first.lib.subsystems.config.GenericSubsystemWithCanCoderConfig;
import first.lib.subsystems.io.IOFactory;
import first.lib.subsystems.io.base.CanCoderIO;
import first.lib.subsystems.io.base.MotorIO;
import first.lib.subsystems.util.CTREStatusSignalManager;
import first.lib.util.Util;

public class GenericSubsystemWithCanCoder<U extends MotorIO, V extends CanCoderInputsAutoLogged>
    extends
    GenericSubsystem<U> {
  protected GenericSubsystemWithCanCoderConfig config;
  protected V cancoderInputs;
  protected CanCoderIO cancoderIO;
  protected String loggingPrefixCancoder;

  public GenericSubsystemWithCanCoder(GenericSubsystemWithCanCoderConfig config, boolean disabled, V cancoderInputs) {
    super(config, disabled);
    this.config = config;
    this.cancoderInputs = cancoderInputs;
    this.cancoderIO = IOFactory.canCoder(config, disabled, ios.getFirst());
    CTREStatusSignalManager.register(cancoderIO, cancoderInputs);
  }

  @Override
  protected void processInputs() {
    if (inputs.size() == 1) {
      Logger.processInputs(getName(), inputs.getFirst());
    } else {
      for (int i = 0; i < inputs.size(); i++) {
        Logger.processInputs(getName() + "/" + config.motorConfigs.get(i).name, inputs.get(i));
      }
    }
    Logger.processInputs(getName() + "/cancoder", cancoderInputs);
  }

  @Override
  public void setCurrentPosition(double unitSetpoint) {
    cancoderIO.setPosition(unitSetpoint / config.cancoderToUnitsRatio);
  }

  @Override
  public void setCurrentPositionAsZero() {
    cancoderIO.setPosition(0.0);
  }

  public void resetOffset() {
    super.setCurrentPosition(cancoderInputs.absolutePositionRotations * config.cancoderToUnitsRatio);
  }

  public void resetOffset(int canCoderRotations) {
    super.setCurrentPosition(
        (cancoderInputs.absolutePositionRotations - canCoderRotations) * config.cancoderToUnitsRatio);
  }

  public void zeroMagnetOffsetImpl() {
    cancoderIO.setMagnetOffset(0);
  }

  public Command zeroMagnetOffset() {
    return Commands.runOnce(this::zeroMagnetOffsetImpl);
  }

  private void printAbsoluteRotationsImpl() {
    cancoderIO.printAbsoluteRotations();
  }

  public Command printAbsoluteRotations() {
    return Commands.runOnce(this::printAbsoluteRotationsImpl);
  }

  public void setMultiTurnPosition(double maximumValuePossible) {
    double offset = (maximumValuePossible / config.cancoderToUnitsRatio) - cancoderIO.getAbsolutePositionSlow();
    cancoderIO.setPosition(offset);
  }

  /**
   * Set the CANcoder's magnet offset so that the mechanism's current pose reads expectedZeroingPositionUnits, then seed
   * the multi-turn position from the absolute position.
   */
  public void zeroMagnetOffsetImpl(double expectedZeroingPositionUnits) {
    cancoderIO.setMagnetOffset(0);
    // cancoder rotations * cancoderToUnitsRatio = units, so units / cancoderToUnitsRatio = cancoder rotations
    double absoluteRotationsAtZeroingPosition = expectedZeroingPositionUnits / config.cancoderToUnitsRatio;
    double magnetOffset = absoluteRotationsAtZeroingPosition - cancoderIO.getAbsolutePositionSlow();
    magnetOffset = Util.rangeModulo(magnetOffset,
        config.canCoderConfig.config.MagnetSensor.AbsoluteSensorDiscontinuityPoint,
        config.canCoderConfig.config.MagnetSensor.AbsoluteSensorDiscontinuityPoint - 1);

    cancoderIO.setMagnetOffset(magnetOffset);
    cancoderIO.setPosition(cancoderIO.getAbsolutePositionSlow() + Math.round(absoluteRotationsAtZeroingPosition));
  }

  /**
   * Set the CANcoder's (multi-turn) position from its absolute position, choosing the turn nearest
   * referencePositionUnits. Needed when the CANcoder turns more than once over the mechanism's travel.
   */
  public void seedPositionFromAbsolute(double referencePositionUnits) {
    cancoderIO.setPosition(cancoderIO.getAbsolutePositionSlow()
        + Math.round(referencePositionUnits / config.cancoderToUnitsRatio));
  }

  public Command zeroMagnetOffset(DoubleSupplier expectedZeroingPositionUnits) {
    return run(() -> zeroMagnetOffsetImpl(expectedZeroingPositionUnits.getAsDouble()));
  }
}
