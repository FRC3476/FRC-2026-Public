package frc.robot.subsystems.drive;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import frc.robot.Robot;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

public class DriveViz {
  private final double MaxSpeed;

  /**
   * Construct a telemetry object, with the specified max speed of the robot
   *
   * @param maxSpeed Maximum speed in meters per second
   */
  private final Field2d field = new Field2d();
  private final TelemetryTable m_elasticField = Telemetry.getTable("Elastic Field");
  public DriveViz(double maxSpeed) {
    MaxSpeed = maxSpeed;
    Telemetry.log("Field", field);
  }

  /* Keep a reference of the last pose to calculate the speeds */
  private Pose2d lastPose = Pose2d.ZERO;
  private double lastTime = Logger.getTimestamp();

  /* Mechanisms to represent the swerve module states */
  private final Mechanism2d[] moduleMechanisms =
      new Mechanism2d[] {
        new Mechanism2d(1, 1), new Mechanism2d(1, 1), new Mechanism2d(1, 1), new Mechanism2d(1, 1),
      };
  /* A direction and length changing ligament for speed representation */
  private final MechanismLigament2d[] moduleSpeeds =
      new MechanismLigament2d[] {
        moduleMechanisms[0]
            .getRoot("RootSpeed", 0.5, 0.5)
            .append(new MechanismLigament2d("Speed", 0.5, 0)),
        moduleMechanisms[1]
            .getRoot("RootSpeed", 0.5, 0.5)
            .append(new MechanismLigament2d("Speed", 0.5, 0)),
        moduleMechanisms[2]
            .getRoot("RootSpeed", 0.5, 0.5)
            .append(new MechanismLigament2d("Speed", 0.5, 0)),
        moduleMechanisms[3]
            .getRoot("RootSpeed", 0.5, 0.5)
            .append(new MechanismLigament2d("Speed", 0.5, 0)),
      };
  /* A direction changing and length constant ligament for module direction */
  private final MechanismLigament2d[] moduleDirections =
      new MechanismLigament2d[] {
        moduleMechanisms[0]
            .getRoot("RootDirection", 0.5, 0.5)
            .append(new MechanismLigament2d("Direction", 0.1, 0, 0, new Color8Bit(Color.WHITE))),
        moduleMechanisms[1]
            .getRoot("RootDirection", 0.5, 0.5)
            .append(new MechanismLigament2d("Direction", 0.1, 0, 0, new Color8Bit(Color.WHITE))),
        moduleMechanisms[2]
            .getRoot("RootDirection", 0.5, 0.5)
            .append(new MechanismLigament2d("Direction", 0.1, 0, 0, new Color8Bit(Color.WHITE))),
        moduleMechanisms[3]
            .getRoot("RootDirection", 0.5, 0.5)
            .append(new MechanismLigament2d("Direction", 0.1, 0, 0, new Color8Bit(Color.WHITE))),
      };

  /* Accept the swerve drive state and telemeterize it to smartdashboard */
  public void telemeterize(SwerveDriveState state) {
    if (state == null || state.Pose == null || state.ModuleVelocities == null) {
      return;
    }
    /* Telemeterize the pose */
    Pose2d pose = state.Pose;
    Logger.recordOutput("Drive/Viz/Pose", pose);

    Pose3d pose3d =
        new Pose3d(
            pose.getX(),
            pose.getY(),
            0.0,
            new Rotation3d(0.0, 0.0, pose.getRotation().getRadians()));
    Logger.recordOutput("Drive/Viz/Pose3d", pose3d);
      field.setRobotPose(pose);
      Telemetry.log("Field", field);
       if (m_elasticField.setType("Field2d")) {
      m_elasticField.log("Robot", toElasticPoses(pose));
    }

    /* Telemeterize the robot's general speeds */
    double currentTime = Logger.getTimestamp();
    double diffTime = currentTime - lastTime;
    lastTime = currentTime;
    Translation2d distanceDiff = pose.minus(lastPose).getTranslation();
    lastPose = pose;
    Translation2d velocities = distanceDiff.div(diffTime);

    Logger.recordOutput("Drive/Viz/Speed", velocities.getNorm());
    Logger.recordOutput("Drive/Viz/VelocityX", velocities.getX());
    Logger.recordOutput("Drive/Viz/VelocityY", velocities.getY());
    Logger.recordOutput("Drive/Viz/OdomPeriod", state.OdometryPeriod);
    Logger.recordOutput("Drive/Viz/ModuleStatesCurrent", state.ModuleVelocities);

    /* Telemeterize the module's states */
    for (int i = 0; i < 4; ++i) {
      moduleSpeeds[i].setAngle(state.ModuleVelocities[i].angle);
      moduleDirections[i].setAngle(state.ModuleVelocities[i].angle);
      moduleSpeeds[i].setLength(state.ModuleVelocities[i].velocity / (2 * MaxSpeed));
    }
  }
    private static double[] toElasticPoses(Pose2d... poses) {
    double[] out = new double[poses.length * 3];
    for (int i = 0; i < poses.length; i++) {
      out[i * 3] = poses[i].getX();
      out[i * 3 + 1] = poses[i].getY();
      out[i * 3 + 2] = poses[i].getRotation().getDegrees();
    }
    return out;
  }
}
