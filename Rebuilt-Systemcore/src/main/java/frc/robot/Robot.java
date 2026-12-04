// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.config.ConfigConstants;
import frc.lib.subsystems.CTREStatusSignalManager;
import frc.lib.util.BatteryLogger;
import frc.lib.util.LoopTimingLogger;
import frc.lib.util.MacAddressUtil;
import frc.lib.util.MagicVirtualSubsystem;
import java.io.File;
import java.io.IOException;
import java.lang.reflect.Field;
import java.nio.file.Files;
import java.util.Arrays;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command2.Command;
import org.wpilib.command2.Command.InterruptionBehavior;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.framework.IterativeRobotBase;
import org.wpilib.math.util.MathShared;
import org.wpilib.math.util.MathSharedStore;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.system.RobotController;
import org.wpilib.system.Threads;
import org.wpilib.system.Watchdog;

import com.ctre.phoenix6.SignalLogger;

public class Robot extends LoggedRobot {
  private static final int kRTPriority = 2;
  private static final int kNonRTPriority = 1;
  private static final double loopOverrunWarningTimeout = 1;

  private Command m_autonomousCommand;
  private final RobotContainer m_robotContainer;

  // Staged NT initialization to avoid cold start topic storm
  private int startupLoopCount = 0;
  private boolean elasticInitialized = false;
  private boolean streamDeckInitialized = false;
  private static final int ELASTIC_INIT_DELAY_LOOPS =
      Constants.elasticButtonsEnabled ? 0 : 0; // ~1.5s at 50Hz
  private static final int STREAMDECK_INIT_DELAY_LOOPS =
      ELASTIC_INIT_DELAY_LOOPS + 0; // ~3.0s at 50Hz

  public Robot() {
    Logger.recordMetadata("CO 2026", "MyProject"); // Set a metadata value
    var hootLogging = SignalLogger.enableAutoLogging(false);
    if(!hootLogging.isOK()){
      DriverStationErrors.reportWarning("Failed to disable CTRE hoot auto-logging", false);
    }
    
    m_robotContainer = new RobotContainer();

    // 6 V is low, but safe. 1678 has set this as low as 4.6.
    RobotController.setBrownoutVoltages(5.0, 5.5);

    switch (Constants.currentMode) {
      case REAL:
        // Log to SystemCore's internal storage under the robot program's user account.
        String LOG_DIRECTORY = "/home/systemcore/logs";
        long MIN_FREE_SPACE = 1000000000;
        var directory = new File(LOG_DIRECTORY);
        if (!directory.isDirectory() && !directory.mkdirs()) {
          DriverStationErrors.reportError("Failed to create log directory: " + LOG_DIRECTORY, false);
        }

        // Ensure that there is enough space on SystemCore to log data.
        if (directory.getFreeSpace() < MIN_FREE_SPACE) {
          var files = directory.listFiles();
          if (files != null) {
            // Sorting the files by name will ensure that the oldest files are deleted first
            files = Arrays.stream(files).sorted().toArray(File[]::new);

            long bytesToDelete = MIN_FREE_SPACE - directory.getFreeSpace();

            for (File file : files) {
              if (file.getName().endsWith(".wpilog")) {
                try {
                  bytesToDelete -= Files.size(file.toPath());
                } catch (IOException e) {
                  System.out.println("Failed to get size of file " + file.getName());
                  continue;
                }
                if (file.delete()) {
                  System.out.println("Deleted " + file.getName() + " to free up space");
                } else {
                  System.out.println("Failed to delete " + file.getName());
                }
                if (bytesToDelete <= 0) {
                  break;
                }
              }
            }
          }
        }
        Logger.addDataReceiver(new WPILOGWriter(LOG_DIRECTORY));
        if (!org.wpilib.driverstation.RobotState.isFMSAttached()) {
          Logger.addDataReceiver(new NT4Publisher());
        }
        break;

      case SIM:
        // Running a physics simulator, log to NT
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case REPLAY:
        // Replaying a log, set up replay source
        setUseTiming(false); // Run as fast as possible
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        break;
    }

    // Start AdvantageKit logger
    Logger.start();

    // Disable LiveWindow telemetry to reduce framework overhead in loopFunc().
    // LiveWindow registers all SubsystemBase instances as Sendable objects and
    // updates them every loop via SmartDashboard.updateValues(), which can cause
    // periodic 50-150ms spikes.
    // LiveWindow.disableAllTelemetry();

    Logger.recordOutput("Robot/Robot MAC", MacAddressUtil.macToString(ConfigConstants.mac));
    Logger.recordOutput("Robot/Robot Identity", ConfigConstants.robotIdentity);

    // Silence Joystick Connection Warnings
    DriverStationBackend.silenceJoystickConnectionAlert(true);

    // Silence Loop Time Overrun Warnings
    try {
      Field watchdogField = IterativeRobotBase.class.getDeclaredField("m_watchdog");
      watchdogField.setAccessible(true);
      Watchdog watchdog = (Watchdog) watchdogField.get(this);
      watchdog.setTimeout(loopOverrunWarningTimeout);
    } catch (Exception e) {
      DriverStationErrors.reportWarning("Failed to disable loop overrun warnings.", false);
    }
    CommandScheduler.getInstance().setPeriod(loopOverrunWarningTimeout);
    // Silence Rotation2d warnings3
    var mathShared = MathSharedStore.getMathShared();
    MathSharedStore.setMathShared(
        new MathShared() {
          @Override
          public void reportError(String error, StackTraceElement[] stackTrace) {
            if (error.startsWith("x and y components of Rotation2d are zero")) {
              return;
            }
            mathShared.reportError(error, stackTrace);
          }

          @Override
          public double getTimestamp() {
            return mathShared.getTimestamp();
          }
        });
    NetworkTableInstance.getDefault()
        .getTable("SmartDashboard")
        .getEntry("Drive/isXLocked")
        .setBoolean(false);
  }

  // @Override
  // protected void loopFunc() {
  //   LoopTimingLogger.startTiming("FullLoopFunc");
  //   super.loopFunc();
  //   LoopTimingLogger.endTiming("FullLoopFunc");
  // }

  @Override
  public void robotPeriodic() {

    // Staged NT initialization: defer dashboard topics to avoid cold start topic storm.
    // Stage 1 (core robot + Logger) runs immediately in the constructor.
    // Stage 2 (Elastic) and Stage 3 (StreamDeck) are deferred here.
    if (!streamDeckInitialized) {
      startupLoopCount++;
      if (!elasticInitialized && startupLoopCount >= ELASTIC_INIT_DELAY_LOOPS) {
        if (Constants.elasticButtonsEnabled) {
          m_robotContainer.initializeElasticDashboard();
          System.out.println("[STARTUP] Elastic dashboard initialized at loop " + startupLoopCount);
        }
        elasticInitialized = true;
      }
      if (startupLoopCount >= STREAMDECK_INIT_DELAY_LOOPS) {
        m_robotContainer.initializeStreamDeck();
        System.out.println("[STARTUP] StreamDeck initialized at loop " + startupLoopCount);
        streamDeckInitialized = true;
      }
    }

    // Start timing measurement for the entire robotPeriodic method
    LoopTimingLogger.startTiming("RobotPeriodic");

    m_robotContainer.updateDriverController();

    // Elevate priority when enabled for responsive control
    if (org.wpilib.driverstation.RobotState.isEnabled()) {
      Threads.setCurrentThreadPriority(kRTPriority);
    } else {
      Threads.setCurrentThreadPriority(0);
    }
    // Threads.setCurrentThreadPriority(true, 99);

    LoopTimingLogger.startTiming("HubStateTracker");
    Logger.recordOutput("RobotState/isInAllianceZone", RobotState.isInAllianceZone());
    HubStateTracker.updateGameData();
    NetworkTableInstance.getDefault()
        .getTable("SmartDashboard")
        .getEntry("Robot/MatchTimer")
        .setDouble(
            Math.max(
                Math.ceil(HubStateTracker.getUntilNextInactive().orElse(0.0) * 10) / 10,
                Math.ceil(HubStateTracker.getUntilNextActive().orElse(0.0) * 10) / 10));
    LoopTimingLogger.endTiming("HubStateTracker");
    // Refresh all registered MotorIO signals once per loop and populate the
    // corresponding MotorInputs objects before commands and subsystem periodics run.
    LoopTimingLogger.startTiming("CTREStatusSignalManager");
    CTREStatusSignalManager.refreshAndReadAll();
    LoopTimingLogger.endTiming("CTREStatusSignalManager");
    LoopTimingLogger.startTiming("MagicVirtualSubsystemPeriodic");
    MagicVirtualSubsystem.runPeriodically();
    LoopTimingLogger.endTiming("MagicVirtualSubsystemPeriodic");
    LoopTimingLogger.startTiming("CommandScheduler");
    CommandScheduler.getInstance().run();
    LoopTimingLogger.endTiming("CommandScheduler");
    RobotState.setIsSafeUnderTrench(m_robotContainer);
    NetworkTableInstance.getDefault()
        .getTable("SmartDashboard")
        .getEntry("Robot/isSafeUnderTrench")
        .setBoolean(RobotState.isSafeUnderTrench);
    NetworkTableInstance.getDefault()
        .getTable("SmartDashboard")
        .getEntry("Robot/isDoneShooting")
        .setBoolean(RobotState.isDoneShooting);

    LoopTimingLogger.startTiming("BatteryLogger");
    BatteryLogger.periodicAfterScheduler();
    LoopTimingLogger.endTiming("BatteryLogger");

    // Reset priority at end of loop to yield CPU to background tasks
    Threads.setCurrentThreadPriority(0);
    LoopTimingLogger.endTiming("RobotPeriodic");
  }

  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {}

  @Override
  public void disabledExit() {}

  @Override
  public void autonomousInit() {
    m_robotContainer.getIntakeRoller().configureCurrentLimits(true);
    m_robotContainer.getDrive().configureCurrentLimits(true);
    RobotState.isDoneShooting = false;
    RobotState.autoCutoff = false;
    HubStateTracker.doneWithAuto = false;
    HubStateTracker.currentShift = HubStateTracker.Shift.AUTO;
    HubStateTracker.gameTimer.reset();
    HubStateTracker.gameTimer.start();

    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  @Override
  public void autonomousPeriodic() {
    LoopTimingLogger.startTiming("AutonomousPeriodic");
    LoopTimingLogger.endTiming("AutonomousPeriodic");
  }

  @Override
  public void autonomousExit() {
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
      m_autonomousCommand = null;
    }
    m_robotContainer.stopAutonomous();
  }

  @Override
  public void teleopInit() {
    m_robotContainer.getIntakeRoller().configureCurrentLimits(false);
    m_robotContainer.getDrive().configureCurrentLimits(false);
    RobotState.spinUpDisabled = true;
    HubStateTracker.gameTimer.reset();
    HubStateTracker.gameTimer.start();
    HubStateTracker.doneWithAuto = true;
  }

  @Override
  public void teleopPeriodic() {
    LoopTimingLogger.startTiming("TeleopPeriodic");
    LoopTimingLogger.endTiming("TeleopPeriodic");
  }

  @Override
  public void teleopExit() {}

  @Override
  public void simulationInit() {}

  @Override
  public void simulationPeriodic() {
    LoopTimingLogger.startTiming("SimulationPeriodic");
    LoopTimingLogger.startTiming("MagicVirtualSubsystemSimulation");
    MagicVirtualSubsystem.runSimulationPeriodically();
    LoopTimingLogger.endTiming("MagicVirtualSubsystemSimulation");
    LoopTimingLogger.startTiming("VizUpdate");
    m_robotContainer.getVisualization().updateViz();
    LoopTimingLogger.endTiming("VizUpdate");
    LoopTimingLogger.endTiming("SimulationPeriodic");
  }

  @Override
  public void utilityInit() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance()
        .schedule(
            m_robotContainer
                .getIntakeRoller()
                .voltageCommand(() -> 1)
                .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance()
        .schedule(
            m_robotContainer
                .getHopper()
                .voltageCommand(() -> 1)
                .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance()
        .schedule(
            m_robotContainer
                .getFeeder()
                .voltageCommand(() -> 0.7)
                .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance()
        .schedule(
            m_robotContainer
                .getShooter()
                .voltageCommand(() -> 0.7)
                .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance()
        .schedule(
            m_robotContainer
                .getIntakePivot()
                .voltageCommand(() -> 0.0)
                .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance()
        .schedule(
            m_robotContainer
                .getHood()
                .voltageCommand(() -> 0.0)
                .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance()
        .schedule(
            m_robotContainer
                .getDrive()
                .joystickDrive(() -> 0, () -> 0, () -> 0, () -> 0, m_robotContainer)
                .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
  }

  @Override
  public void utilityPeriodic() {
    LoopTimingLogger.startTiming("TestPeriodic");
    LoopTimingLogger.endTiming("TestPeriodic");
  }

  @Override
  public void utilityExit() {
    CommandScheduler.getInstance().cancelAll();
  }
}
