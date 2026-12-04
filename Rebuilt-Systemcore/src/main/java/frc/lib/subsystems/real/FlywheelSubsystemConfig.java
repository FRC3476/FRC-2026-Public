package frc.lib.subsystems.real;

public class FlywheelSubsystemConfig extends ServoMotorSubsystemWithFollowersConfig {
  /** Use licensed FOC for both ordinary voltage control and voltage identification. */
  public boolean voltageFOCEnabled = false;

  /** Velocity tolerance for isAtSetpoint() in subsystem units/sec. */
  public double velocitySetpointTolerance = 60.0;

  /** Returns the total motor count (leader + followers) for simulation. */
  public int getTotalMotorCount() {
    return 1 + (followers != null ? followers.length : 0);
  }

  public static class FlywheelFollowerConfig extends FollowerConfig {
    /** Velocity tolerance for isAtSetpoint() in subsystem units/sec. */
    public double velocitySetpointTolerance = 60.0;
  }

  {
    super.followers = new FlywheelFollowerConfig[] {};
  }
}
