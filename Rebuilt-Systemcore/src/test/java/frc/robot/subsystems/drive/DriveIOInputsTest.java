package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class DriveIOInputsTest {
  @Test
  void generatedInputsCanLogAndReplayFourModules() {
    var inputs = new DriveIOInputsAutoLogged();
    assertEquals(4, inputs.ModulePositions.length);
    assertEquals(4, inputs.ModuleVelocities.length);
    assertEquals(4, inputs.ModuleTargets.length);
    for (int i = 0; i < 4; i++) {
      assertNotNull(inputs.ModulePositions[i]);
      assertNotNull(inputs.ModuleVelocities[i]);
      assertNotNull(inputs.ModuleTargets[i]);
    }

    inputs.Pose = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(45));
    inputs.gyroAngle = 0.75;
    assertFalse(inputs.tiltValid);
    inputs.tiltValid = true;
    inputs.gyroPitch = Math.toRadians(2.8);
    inputs.ModulePositions[0].distance = 1.25;
    var table = new LogTable(0);
    inputs.toLog(table);

    var replay = new DriveIOInputsAutoLogged();
    replay.fromLog(table);
    assertEquals(inputs.Pose, replay.Pose);
    assertEquals(0.75, replay.gyroAngle);
    assertTrue(replay.tiltValid);
    assertEquals(inputs.gyroPitch, replay.gyroPitch);
    assertEquals(1.25, replay.ModulePositions[0].distance);
    assertEquals(4, replay.ModuleVelocities.length);
  }

  @Test
  void oldLogsAndDisabledIoDoNotClaimValidTilt() {
    var replay = new DriveIOInputsAutoLogged();
    replay.fromLog(new LogTable(0));
    assertFalse(replay.tiltValid);
  }
}
