package frc.robot.subsystems.vision;

import org.wpilib.math.geometry.Pose3d;

public record PoseObservation(
    Pose3d robotPose,
    double timestampSeconds,
    double ambiguity,
    int id,
    double stdDevX,
    double stdDevY,
    double stdDevT) {}
