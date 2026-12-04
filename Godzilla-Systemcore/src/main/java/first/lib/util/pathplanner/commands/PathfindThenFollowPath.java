package first.lib.util.pathplanner.commands;

import first.lib.util.pathplanner.config.RobotConfig;
import first.lib.util.pathplanner.controllers.PathFollowingController;
import first.lib.util.pathplanner.path.GoalEndState;
import first.lib.util.pathplanner.path.IdealStartingState;
import first.lib.util.pathplanner.path.PathConstraints;
import first.lib.util.pathplanner.path.PathPlannerPath;
import first.lib.util.pathplanner.util.DriveFeedforwards;
import first.lib.util.pathplanner.util.FlippingUtil;
import java.util.Set;
import java.util.function.BiConsumer;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SequentialCommandGroup;
import org.wpilib.command2.Subsystem;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** Command group that will pathfind to the start of a path, then follow that path */
public class PathfindThenFollowPath extends SequentialCommandGroup {
  /**
   * Constructs a new PathfindThenFollowPath command group.
   *
   * @param goalPath the goal path to follow
   * @param pathfindingConstraints the path constraints for pathfinding
   * @param poseSupplier a supplier for the robot's current pose
   * @param currentRobotRelativeSpeeds a supplier for the robot's current robot relative speeds
   * @param output Output function that accepts robot-relative ChassisVelocities and feedforwards for each drive motor.
   *        If using swerve, these feedforwards will be in FL, FR, BL, BR order. If using a differential drive, they
   *        will be in L, R order.
   *        <p>
   *        NOTE: These feedforwards are assuming unoptimized module states. When you optimize your module states, you
   *        will need to reverse the feedforwards for modules that have been flipped
   * @param controller Path following controller that will be used to follow the path
   * @param robotConfig The robot configuration
   * @param shouldFlipPath Should the target path be flipped to the other side of the field? This will maintain a global
   *        blue alliance origin.
   * @param requirements the subsystems required by this command (drive subsystem)
   */
  public PathfindThenFollowPath(
      PathPlannerPath goalPath,
      PathConstraints pathfindingConstraints,
      Supplier<Pose2d> poseSupplier,
      Supplier<ChassisVelocities> currentRobotRelativeSpeeds,
      BiConsumer<ChassisVelocities, DriveFeedforwards> output,
      PathFollowingController controller,
      RobotConfig robotConfig,
      BooleanSupplier shouldFlipPath,
      Subsystem... requirements) {
    addCommands(
        new PathfindingCommand(
            goalPath,
            pathfindingConstraints,
            poseSupplier,
            currentRobotRelativeSpeeds,
            output,
            controller,
            robotConfig,
            shouldFlipPath,
            requirements),
        // Use a deferred command to generate an on-the-fly path to join
        // the end of the pathfinding command to the start of the path
        Commands.defer(
            () -> {
              if (goalPath.numPoints() < 2) {
                return Commands.none();
              }

              Pose2d startPose = poseSupplier.get();
              ChassisVelocities startSpeeds = currentRobotRelativeSpeeds.get();
              ChassisVelocities startFieldSpeeds = startSpeeds.toFieldRelative(startPose.getRotation());
              Rotation2d startHeading = new Rotation2d(startFieldSpeeds.vx, startFieldSpeeds.vy);

              Pose2d endWaypoint = new Pose2d(goalPath.getPoint(0).position, goalPath.getInitialHeading());
              boolean shouldFlip = shouldFlipPath.getAsBoolean() && !goalPath.preventFlipping;
              if (shouldFlip) {
                endWaypoint = FlippingUtil.flipFieldPose(endWaypoint);
              }

              GoalEndState endState;
              if (goalPath.getIdealStartingState() != null) {
                Rotation2d endRot = goalPath.getIdealStartingState().rotation();
                if (shouldFlip) {
                  endRot = FlippingUtil.flipFieldRotation(endRot);
                }
                endState = new GoalEndState(goalPath.getIdealStartingState().velocityMPS(), endRot);
              } else {
                endState = new GoalEndState(
                    pathfindingConstraints.maxVelocityMPS(), startPose.getRotation());
              }

              PathPlannerPath joinPath = new PathPlannerPath(
                  PathPlannerPath.waypointsFromPoses(
                      new Pose2d(startPose.getTranslation(), startHeading), endWaypoint),
                  pathfindingConstraints,
                  new IdealStartingState(
                      Math.hypot(startSpeeds.vx, startSpeeds.vy), startPose.getRotation()),
                  endState);
              joinPath.preventFlipping = true;

              return new FollowPathCommand(
                  joinPath,
                  poseSupplier,
                  currentRobotRelativeSpeeds,
                  output,
                  controller,
                  robotConfig,
                  shouldFlipPath,
                  requirements);
            },
            Set.of(requirements)),
        new FollowPathCommand(
            goalPath,
            poseSupplier,
            currentRobotRelativeSpeeds,
            output,
            controller,
            robotConfig,
            shouldFlipPath,
            requirements));
  }
}
