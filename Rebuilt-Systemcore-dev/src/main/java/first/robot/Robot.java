// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import com.ctre.phoenix6.SignalLogger;

import first.config.ConfigConstants;
import first.lib.subsystems.VirtualSubsystem;
import first.lib.subsystems.util.CTREStatusSignalManager;
import first.lib.util.BatteryLogger;
import first.lib.util.CTREUtil;
import first.lib.util.LoopTimingLogger;
import first.lib.util.MacAddressUtil;
import first.lib.util.SerialNumberUtil;
import first.robot.generated.BuildConstants;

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
import org.wpilib.system.Watchdog;

public class Robot extends LoggedRobot {
  private static final double loopOverrunWarningTimeout = 1;

  private Command m_autonomousCommand;
  private final RobotContainer m_robotContainer;

  public Robot() {
    setupLogger();
    recordMetadata();
    identifyRobot();
    CTREUtil.tryUntilOK(() -> SignalLogger.enableAutoLogging(false));
    m_robotContainer = new RobotContainer();
    RobotController.setBrownoutVoltages(5.0, 5.5);
    silenceJoystickConnectionWarning();
    silenceLoopOverrunWarning();
    silenceRotation2dWarning();
  }

  @Override
  public void robotPeriodic() {
    LoopTimingLogger.startTiming("RobotPeriodic");

    m_robotContainer.updateDriverController();

    LoopTimingLogger.startTiming("HubStateTracker");
    HubStateTracker.updateGameData();
    LoopTimingLogger.endTiming("HubStateTracker");

    Logger.recordOutput("RobotState/isInAllianceZone", RobotState.isInAllianceZone());
    NetworkTableInstance.getDefault().getTable("SmartDashboard").getEntry("Robot/MatchTimer")
        .setDouble(Math.max(Math.ceil(HubStateTracker.getUntilNextInactive().orElse(0.0) * 10) / 10,
            Math.ceil(HubStateTracker.getUntilNextActive().orElse(0.0) * 10) / 10));
    // Refresh all registered MotorIO signals once per loop and populate the
    // corresponding MotorInputs objects before commands and subsystem periodics run.

    LoopTimingLogger.startTiming("CTREStatusSignalManager");
    CTREStatusSignalManager.refreshAndReadAll();
    LoopTimingLogger.endTiming("CTREStatusSignalManager");

    VirtualSubsystem.runAllPeriodic();

    LoopTimingLogger.startTiming("CommandScheduler");
    CommandScheduler.getInstance().run();
    LoopTimingLogger.endTiming("CommandScheduler");

    VirtualSubsystem.runAllPeriodicAfterScheduler();

    RobotState.setIsSafeUnderTrench(m_robotContainer);
    NetworkTableInstance.getDefault().getTable("SmartDashboard").getEntry("Robot/isSafeUnderTrench")
        .setBoolean(RobotState.isSafeUnderTrench);
    NetworkTableInstance.getDefault().getTable("SmartDashboard").getEntry("Robot/isDoneShooting")
        .setBoolean(RobotState.isDoneShooting);

    LoopTimingLogger.startTiming("BatteryLogger");
    BatteryLogger.periodicAfterScheduler();
    LoopTimingLogger.endTiming("BatteryLogger");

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
  public void teleopPeriodic() {}

  @Override
  public void teleopExit() {}

  @Override
  public void simulationInit() {}

  @Override
  public void simulationPeriodic() {
    LoopTimingLogger.startTiming("SimulationPeriodic");

    LoopTimingLogger.startTiming("VizUpdate");
    m_robotContainer.getVisualization().updateViz();
    LoopTimingLogger.endTiming("VizUpdate");

    VirtualSubsystem.runAllSimulationPeriodic();
    VirtualSubsystem.runAllSimulationPeriodicAfterScheduler();

    LoopTimingLogger.endTiming("SimulationPeriodic");
  }

  @Override
  public void utilityInit() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().schedule(m_robotContainer.getIntakeRoller().voltageCommand(() -> 1)
        .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance().schedule(m_robotContainer.getHopper().voltageCommand(() -> 1)
        .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance().schedule(m_robotContainer.getFeeder().voltageCommand(() -> 0.7)
        .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance().schedule(m_robotContainer.getShooter().voltageCommand(() -> 0.7)
        .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance().schedule(m_robotContainer.getIntakePivot().voltageCommand(() -> 0.0)
        .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance().schedule(m_robotContainer.getHood().voltageCommand(() -> 0.0)
        .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance()
        .schedule(m_robotContainer.getDrive().joystickDrive(() -> 0, () -> 0, () -> 0, () -> 0, m_robotContainer)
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

  protected void recordMetadata() {
    Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
    Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
    Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
    Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
    Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
    switch (BuildConstants.DIRTY) {
      case 0:
        Logger.recordMetadata("GitDirty", "All changes committed");
        break;
      case 1:
        Logger.recordMetadata("GitDirty", "Uncommitted changes");
        break;
      default:
        Logger.recordMetadata("GitDirty", "Unknown");
        break;
    }
  }

  protected void setupLogger() {
    switch (ConfigConstants.currentMode) {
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
        if (!RobotState.isFMSAttached()) {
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

    Logger.start();
  }

  protected void identifyRobot() {
    Logger.recordOutput("Identity/MAC", MacAddressUtil.CACHED_MAC_STRING);
    Logger.recordOutput("Identity/MAC Inferred Identity", MacAddressUtil.ROBOT_IDENTITY);
    Logger.recordOutput("Identity/Serial Number", SerialNumberUtil.CACHED_SERIAL_STRING);
    Logger.recordOutput("Identity/Serial Inferred Identity", SerialNumberUtil.ROBOT_IDENTITY);
    Logger.recordOutput("Identity/Robot Identity", ConfigConstants.robotIdentity);
  }

  protected void silenceJoystickConnectionWarning() {
    DriverStationBackend.silenceJoystickConnectionAlert(true);
  }

  protected void silenceLoopOverrunWarning() {
    try {
      Field watchdogField = IterativeRobotBase.class.getDeclaredField("m_watchdog");
      watchdogField.setAccessible(true);
      Watchdog watchdog = (Watchdog) watchdogField.get(this);
      watchdog.setTimeout(loopOverrunWarningTimeout);
    } catch (Exception e) {
      DriverStationErrors.reportWarning("Failed to disable loop overrun warnings.", false);
    }
    CommandScheduler.getInstance().setPeriod(loopOverrunWarningTimeout);
  }

  protected void silenceRotation2dWarning() {
    var mathShared = MathSharedStore.getMathShared();
    MathSharedStore.setMathShared(new MathShared() {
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
  }
}
