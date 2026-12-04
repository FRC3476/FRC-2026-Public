// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.commands;

import org.wpilib.command2.Commands;
import org.wpilib.command2.SequentialCommandGroup;
import org.wpilib.command2.WaitCommand;
import org.wpilib.command2.button.CommandNiDsXboxController;
import org.wpilib.driverstation.GenericHID.RumbleType;

// NOTE: Consider using this command inline, rather than writing a subclass. For more
// information, see:
// https://docs.wpilib.org/en/stable/docs/software/commandbased/convenience-features.html
public class Rumble extends SequentialCommandGroup {
  /** Creates a new score. */
  public Rumble(
      CommandNiDsXboxController controller,
      double duration,
      double intensity,
      RumbleType rumbleType) {
    // Add your commands in the addCommands() call, e.g.
    addCommands(
        Commands.runOnce(() -> controller.getHID().setRumble(rumbleType, intensity)),
        new WaitCommand(duration),
        Commands.runOnce(() -> controller.getHID().setRumble(rumbleType, 0.0)));
  }
}
