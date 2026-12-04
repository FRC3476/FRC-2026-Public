// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package first.robot;


import com.ctre.phoenix6.configs.*;
import org.wpilib.math.util.Units;

/** Robot-wide constants. Each subsystem's constants live next to it (e.g. subsystems/intake/IntakeConstants). */
public final class Constants {
  public static boolean disableHAL = false;

  public static void disableHAL() {
    disableHAL = true;
  }

  public static final double LOOP_PERIOD_SECS = 0.02;
  public static final long PIVOT_ZERO_SLEEP_MS = 200;

  public static final double kSteerJoystickDeadband = 0.012;
  public static final double kRobotMassKg = Units.lbsToKilograms(147.92);
  public static final double kRobotMomentOfInertia = 2 * 9.38; // kg * m^2
  public static final double kCOGHeightMeters = Units.inchesToMeters(0.0);

  public static double kAlignOffset = 0.5;
  public static double kAlignOffsetFB = 0.0;
}
