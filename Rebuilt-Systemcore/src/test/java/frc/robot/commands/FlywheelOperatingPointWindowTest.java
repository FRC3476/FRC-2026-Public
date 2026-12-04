package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;

import frc.lib.subsystems.FlywheelTuningInputs;
import org.junit.jupiter.api.Test;

class FlywheelOperatingPointWindowTest {
  @Test
  void distinctFramesAvoidAnAliasedFalseDisagreementBetweenLinkedMotors() {
    var c = FlywheelAutoTuneConfig.forFeederVoltage().voltageCharacterizationSettling();
    var window = new FlywheelOperatingPointWindow(c);
    var motors =
        new FlywheelTuningInputs[] {new FlywheelTuningInputs(), new FlywheelTuningInputs()};
    double rpmToRadians = 2 * Math.PI / 60;
    for (int tick = 1; tick <= 200; tick++) {
      double now = tick * 0.02;
      // A scheduler sample phase can bias opposite polarities in different directions.
      motors[0].velocity = 2074.3 * rpmToRadians;
      motors[1].velocity = -2121.5 * rpmToRadians;
      for (int motor = 0; motor < motors.length; motor++) {
        var input = motors[motor];
        input.motorVoltage = motor == 0 ? 4 : -4;
        input.timestamps = new double[5];
        input.velocities = new double[5];
        for (int frame = 0; frame < 5; frame++) {
          double time = now - 0.02 + (frame + 1) * 0.004;
          input.timestamps[frame] = time;
          input.velocities[frame] =
              (motor == 0 ? 1 : -1)
                  * (2098.4 + 80 * Math.sin(2 * Math.PI * 50 * time + motor))
                  * rpmToRadians;
        }
      }
      window.add(now, motors);
    }
    var averages = window.averages();
    assertNotNull(averages);
    assertEquals(2098.4, averages[0].velocity() / rpmToRadians, 0.5);
    assertEquals(-2098.4, averages[1].velocity() / rpmToRadians, 0.5);
    assertEquals(250, averages[0].velocitySampleRateHz(), 0.1);
    assertEquals(250, averages[1].velocitySampleRateHz(), 0.1);
    assertEquals(4, averages[0].voltage(), 1e-9);
    assertEquals(-4, averages[1].voltage(), 1e-9);
    // The instantaneous readings would falsely exceed the unchanged 2% agreement limit.
    assertTrue(
        Math.abs(Math.abs(motors[1].velocity) - motors[0].velocity)
            > FlywheelAutoTuneConfig.forFeederVoltage().tolerance(motors[0].velocity, false));
  }

  @Test
  void missingSlowOrStaleFollowerFramesCannotQualifyAnOperatingPoint() {
    var c = FlywheelAutoTuneConfig.forFeederVoltage().voltageCharacterizationSettling();
    for (int followerSamples : new int[] {0, 1, 5}) {
      var window = new FlywheelOperatingPointWindow(c);
      var motors =
          new FlywheelTuningInputs[] {new FlywheelTuningInputs(), new FlywheelTuningInputs()};
      for (int tick = 1; tick <= 200; tick++) {
        double now = tick * 0.02;
        for (int motor = 0; motor < motors.length; motor++) {
          var input = motors[motor];
          int count = motor == 0 ? 5 : followerSamples;
          if (motor == 1 && followerSamples == 5 && now > 3) count = 0;
          input.velocity = motor == 0 ? 200 : -200;
          input.motorVoltage = motor == 0 ? 4 : -4;
          input.timestamps = new double[count];
          input.velocities = new double[count];
          for (int frame = 0; frame < count; frame++) {
            input.timestamps[frame] = now - 0.02 + (frame + 1) * 0.02 / count;
            input.velocities[frame] = input.velocity;
          }
        }
        window.add(now, motors);
      }
      assertNull(window.averages(), "Follower sample count " + followerSamples);
    }
  }
}
