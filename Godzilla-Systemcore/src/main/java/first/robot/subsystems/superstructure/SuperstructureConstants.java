package first.robot.subsystems.superstructure;

import org.wpilib.math.util.Units;
import first.robot.subsystems.elevator.ElevatorConstants;
import first.robot.subsystems.endeffector.EndEffectorConstants;

public class SuperstructureConstants {

  public static double CLIMB_ENDEFFECTOR_SAFE_RADIANS = EndEffectorConstants.PIVOT_CLIMB_SAFE_RADIANS;

  public static double LOW_IN_SAFE_ELEVATOR_HEIGHT_METERS = Units.inchesToMeters(12.9);
  public static double HIGH_IN_SAFE_ELEVATOR_HEIGHT_METERS = Units.inchesToMeters(45.7);

  public static double STOW_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_ZERO_SETPOINT_METER;
  public static double STOW_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.MIN_ANGLE_RADIANS;

  public static double STOW_CORAL_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_ZERO_SETPOINT_METER;
  public static double STOW_CORAL_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.MIN_ANGLE_RADIANS;

  public static double STOW_ALGAE_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_ZERO_SETPOINT_METER;
  public static double STOW_ALGAE_ENDEFFECTOR_ROTATION_RADIANS = 0;

  public static double INTAKE_CORAL_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_ZERO_SETPOINT_METER;
  public static double INTAKE_CORAL_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.MIN_ANGLE_RADIANS;

  public static double INTAKE_CORAL_L1_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_ZERO_SETPOINT_METER;
  public static double INTAKE_CORAL_L1_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.MIN_ANGLE_RADIANS;

  public static double FEED_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_ZERO_SETPOINT_METER;
  public static double FEED_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.MIN_ANGLE_RADIANS;

  public static double CORAL_STUCK_UNDER_FEEDER_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_ZERO_SETPOINT_METER;
  public static double CORAL_STUCK_UNDER_FEEDER_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.MAX_SAFE_ANGLE_RADIANS;

  public static double L1_AIM_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_ZERO_SETPOINT_METER;
  public static double L1_AIM_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.MIN_ANGLE_RADIANS
      + Units.rotationsToRadians(.02);
  public static double L2_AIM_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_L2_AGAINST_REEF_SETPOINT_METER;
  public static double L2_AIM_AWAY_FROM_REEF_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_L2_AWAY_FROM_REEF_SETPOINT_METER;
  public static double L2_AIM_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.L2_AGAINST_REEF_ANGLE_RADIANS;
  public static double L2_AIM_AWAY_FROM_REEF_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.L2_L3_AWAY_FROM_REEF_ANGLE_RADIANS;

  public static double L3_AIM_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_L3_AGAINST_REEF_SETPOINT_METER;
  public static double L3_AIM_AWAY_FROM_REEF_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_L3_AWAY_FROM_REEF_SETPOINT_METER;
  public static double L3_AIM_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.L3_AGAINST_REEF_ANGLE_RADIANS;
  public static double L3_AIM_AWAY_FROM_REEF_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.L2_L3_AWAY_FROM_REEF_ANGLE_RADIANS;

  public static double L4_AIM_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_L4_AGAINST_REEF_SETPOINT_METER;
  public static double L4_PRESCORE_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_L3_AGAINST_REEF_SETPOINT_METER;
  public static double L4_PRESCORE_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.L3_AGAINST_REEF_ANGLE_RADIANS;
  public static double L4_AIM_AWAY_FROM_REEF_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_L4_AWAY_FROM_REEF_SETPOINT_METER;
  public static double L4_AIM_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.L4_AGAINST_REEF_ANGLE_RADIANS;
  public static double L4_AIM_AWAY_FROM_REEF_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.L4_AWAY_FROM_REEF_ANGLE_RADIANS;

  public static double L1_SCORE_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_ZERO_SETPOINT_METER;
  public static double L1_SCORE_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.MIN_ANGLE_RADIANS;

  public static double L2_SCORE_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_L2_AGAINST_REEF_SETPOINT_METER;
  // Away from reef 7.078988deg
  public static double L2_SCORE_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.L2_AGAINST_REEF_ANGLE_RADIANS;
  // Away from reef 17.7998883deg

  public static double L3_SCORE_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_L3_AGAINST_REEF_SETPOINT_METER;
  // Away from reef 23.003301deg
  public static double L3_SCORE_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.L3_AGAINST_REEF_ANGLE_RADIANS;
  // Away from reef 17.7998883deg

  public static double L4_SCORE_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_L4_AGAINST_REEF_SETPOINT_METER;
  public static double L4_SCORE_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.L4_AGAINST_REEF_ANGLE_RADIANS; // Away
                                                                                                                   // from
                                                                                                                   // reef
                                                                                                                   // (no
                                                                                                                   // against)

  public static double L1_FADEAWAY_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_L1_AGAINST_REEF_FADEAWAY_SETPOINT_METER;
  public static double L1_FADEAWAY_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.L1_FADEAWAY_ANGLE_RADIANS;

  public static double L2_FADEAWAY_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_L2_AGAINST_REEF_FADEAWAY_SETPOINT_METER;
  public static double L2_FADEAWAY_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.MAX_SAFE_ANGLE_RADIANS;

  public static double L3_FADEAWAY_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_L3_AGAINST_REEF_FADEAWAY_SETPOINT_METER;
  public static double L3_FADEAWAY_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.L3_FADEAWAY_ANGLE_RADIANS;

  public static double L4_FADEAWAY_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_L4_AGAINST_REEF_FADEAWAY_SETPOINT_METER;
  public static double L4_FADEAWAY_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.MAX_SAFE_ANGLE_RADIANS;

  public static double ALGAE_HIGH_INTAKE_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_L3_ALGAE_AGAINST_REEF_SETPOINT_METER;
  public static double ALGAE_HIGH_INTAKE_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.ALGAE_REMOVAL_ANGLE_RADIANS;

  public static double ALGAE_LOW_INTAKE_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_L2_ALGAE_AGAINST_REEF_SETPOINT_METER;
  public static double ALGAE_LOW_INTAKE_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.ALGAE_REMOVAL_ANGLE_RADIANS;

  public static double PROCESSOR_AIM_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_ZERO_SETPOINT_METER;
  public static double PROCESSOR_AIM_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.PROCESSOR_ANGLE_RADIANS;

  public static double BARGE_AIM_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_BARGE_SETPOINT_METER;
  public static double BARGE_AIM_FORWARD_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.BARGE_FORWARD_ANGLE_RADIANS;
  public static double BARGE_AIM_BACKWARD_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.BARGE_BACKWARD_ANGLE_RADIANS;
  public static double BARGE_AIM_CENTER_ENDEFFECTOR_ROTATION_RADIANS = (BARGE_AIM_BACKWARD_ENDEFFECTOR_ROTATION_RADIANS
      + BARGE_AIM_FORWARD_ENDEFFECTOR_ROTATION_RADIANS)
      / 2;

  public static double ALGAE_GROUND_INTAKE_ELEVATOR_HEIGHT_METER = ElevatorConstants.ELEVATOR_ZERO_SETPOINT_METER;
  public static double ALGAE_GROUND_INTAKE_ENDEFFECTOR_ROTATION_RADIANS = EndEffectorConstants.ALGAE_GROUND_ANGLE_RADIANS;
}
