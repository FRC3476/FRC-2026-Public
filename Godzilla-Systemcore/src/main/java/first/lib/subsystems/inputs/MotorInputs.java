package first.lib.subsystems.inputs;

import org.littletonrobotics.junction.AutoLog;

@AutoLog
public class MotorInputs {
  public void setConnected(boolean input) {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
  }

  public void setVelocity(double input) {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
  }

  public void setPosition(double input) {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
  }

  public void setVolts(double input) {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
  }

  public void setCurrentStator(double input) {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
  }

  public void setCurrentSupply(double input) {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
  }

  public void setRotorPosition(double input) {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
  }

  public void setVelocities(double[] input) {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
  }

  public void setTimestamps(double[] input) {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
  }

  public boolean getConnected() {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
    return false;
  }

  public double getVelocity() {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
    return 0;
  }

  public double getPosition() {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
    return 0;
  }

  public double getVolts() {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
    return 0;
  }

  public double getCurrentStator() {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
    return 0;
  }

  public double getCurrentSupply() {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
    return 0;
  }

  public double getRotorPosition() {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
    return 0;
  }

  public void setClosedLoopError(double input) {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
  }

  public double getClosedLoopError() {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
    return 0;
  }

  public void setReferenceVelocity(double input) {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
  }

  /** The closed-loop reference's slope: for MotionMagic, the profile's planned velocity (units/s). */
  public double getReferenceVelocity() {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
    return 0;
  }

  public double[] getVelocities() {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
    return new double[] {};
  }

  public double[] getTimestamps() {
    System.out.println("Warning: default MotorInputs used. Expect strange behavior.");
    return new double[] {};
  }
}
