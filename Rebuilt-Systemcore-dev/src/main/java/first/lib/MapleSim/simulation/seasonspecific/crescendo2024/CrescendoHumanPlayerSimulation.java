package first.lib.MapleSim.simulation.seasonspecific.crescendo2024;

import static first.lib.MapleSim.utils.LegacyFieldMirroringUtils2024.toCurrentAllianceTranslation;

import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.Timer;

import first.lib.MapleSim.simulation.SimulatedArena;
import first.lib.MapleSim.simulation.gamepieces.GamePieceOnFieldSimulation;

public class CrescendoHumanPlayerSimulation implements SimulatedArena.Simulatable {
  private static final Translation2d BLUE_SOURCE_POSITION = new Translation2d(15.6, 0.8);
  private double previousThrowTimeSeconds = 0;
  private final Arena2024Crescendo arena;

  public CrescendoHumanPlayerSimulation(Arena2024Crescendo arena) {
    this.arena = arena;
  }

  @Override
  public void simulationSubTick(int subTickNum) {
    if (!RobotState.isTeleopEnabled())
      return;

    if (Timer.getMonotonicTimestamp() - previousThrowTimeSeconds < 1)
      return;

    final Translation2d sourcePosition = toCurrentAllianceTranslation(BLUE_SOURCE_POSITION);
    /* if there is any game-piece 0.5 meters within the human player station, we don't throw a new note */
    for (GamePieceOnFieldSimulation gamePiece : arena.gamePiecesOnField())
      if (gamePiece instanceof CrescendoNoteOnField
          && gamePiece.getPoseOnField().getTranslation().getDistance(sourcePosition) < 1)
        return;

    /* otherwise, place a note */
    arena.addGamePiece(new CrescendoNoteOnField(sourcePosition));
    previousThrowTimeSeconds = Timer.getMonotonicTimestamp();
  }
}
