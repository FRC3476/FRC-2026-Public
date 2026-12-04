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

import first.robot.generated.BuildConstants;

import first.config.ConfigConstants;

import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.DriveMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerMotorArrangement;
// import org.wpilib.networktables.NetworkTableInstance;
// import org.wpilib.util.datalog.StringLogEntry;
// import org.wpilib.system.DataLogManager;
import first.lib.util.LoopTimingLogger;
import first.lib.subsystems.VirtualSubsystem;
import first.lib.subsystems.util.CTREStatusSignalManager;
import first.robot.commands.DriveCommands;
import first.robot.generated.TunerConstants;
import first.robot.subsystems.superstructure.SuperstructureState;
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
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.framework.IterativeRobotBase;
import org.wpilib.system.RobotController;
import org.wpilib.system.Threads;
import org.wpilib.system.Watchdog;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to each mode, as
 * described in the TimedRobot documentation. If you change the name of this class or the package after creating this
 * project, you must also update the build.gradle file in the project.
 */
public class Robot extends LoggedRobot {
  private static final double loopOverrunWarningTimeout = 0.2;
  private Command autonomousCommand;
  private RobotContainer robotContainer;

  /** The robot's container (subsystems and controls); used by the sim test harness. */
  public RobotContainer getRobotContainer() {
    return robotContainer;
  }

  public Robot() {
    // Record metadata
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
        Logger.recordMetadata("GitDirty", "Uncomitted changes");
        break;
      default:
        Logger.recordMetadata("GitDirty", "Unknown");
        break;
    }

    setupLogger();

    // Check for valid swerve config
    var modules = new SwerveModuleConstants[] {
        TunerConstants.FrontLeft,
        TunerConstants.FrontRight,
        TunerConstants.BackLeft,
        TunerConstants.BackRight
    };
    for (var constants : modules) {
      if (constants.DriveMotorType != DriveMotorArrangement.TalonFX_Integrated
          || constants.SteerMotorType != SteerMotorArrangement.TalonFX_Integrated) {
        throw new RuntimeException(
            "You are using an unsupported swerve configuration, which this template does not support without manual customization. The 2025 release of Phoenix supports some swerve configurations which were not available during 2025 beta testing, preventing any development and support from the AdvantageKit developers.");
      }
    }

    // Adjust loop overrun warning timeout
    try {
      Field watchdogField = IterativeRobotBase.class.getDeclaredField("m_watchdog");
      watchdogField.setAccessible(true);
      Watchdog watchdog = (Watchdog) watchdogField.get(this);
      watchdog.setTimeout(loopOverrunWarningTimeout);
    } catch (Exception e) {
      DriverStationErrors.reportWarning("Failed to disable loop overrun warnings.", false);
    }
    CommandScheduler.getInstance().setPeriod(loopOverrunWarningTimeout);

    // Instantiate our RobotContainer. This will perform all our button bindings,
    // and put our autonomous chooser on the dashboard.
    robotContainer = new RobotContainer();

    // configure brown out voltage
    RobotController.setBrownoutVoltages(6.5, 7.0); // recover 0.5 V above (the minimum alpha-8 allows)

    // StringLogEntry entry = new StringLogEntry(DataLogManager.getLog(), "/ntlog");
    // NetworkTableInstance.getDefault()
    // .addLogger(
    // 0,
    // 100,
    // event ->
    // entry.append(
    // event.logMessage.filename
    // + ":"
    // + event.logMessage.line
    // + ":"
    // + event.logMessage.message));
  }

  /** This function is called periodically during all modes. */
  @Override
  public void robotPeriodic() {

    // Start timing measurement for the entire robotPeriodic method
    LoopTimingLogger.startTiming("RobotPeriodic");

    // Optionally switch the thread to high priority to improve loop
    // timing (see the template project documentation for details)
    Threads.setCurrentThreadPriority(99);

    // Refresh all registered mechanism CTRE signals once per loop and populate their inputs, before the virtual
    // subsystems and the scheduler read them. (The drive refreshes its own signals.)
    LoopTimingLogger.startTiming("CTREStatusSignalManager");
    CTREStatusSignalManager.refreshAndReadAll();
    LoopTimingLogger.endTiming("CTREStatusSignalManager");

    // State machines (managers) and other virtual subsystems that run before the scheduler
    VirtualSubsystem.runAllPeriodic();

    // Runs the Scheduler. This is responsible for polling buttons, adding
    // newly-scheduled commands, running already-scheduled commands, removing
    // finished or interrupted commands, and running subsystem periodic() methods.
    // This must be called from the robot's periodic block in order for anything in
    // the Command-based framework to work.
    LoopTimingLogger.startTiming("CommandScheduler");
    CommandScheduler.getInstance().run();
    LoopTimingLogger.endTiming("CommandScheduler");

    // Virtual subsystems that run after the scheduler (RobotState, the intake coral sensor)
    VirtualSubsystem.runAllPeriodicAfterScheduler();

    // Return to non-RT thread priority (do not modify the first argument)
    Threads.setCurrentThreadPriority(-1);

    // End timing measurement for the entire robotPeriodic method
    LoopTimingLogger.endTiming("RobotPeriodic");
  }

  /** This function is called once when the robot is disabled. */
  @Override
  public void disabledInit() {
    // robotContainer
    // .getLed()
    // .setDefaultCommand(new DisabledLedCommand(robotContainer).ignoringDisable(true));
  }

  /** This function is called periodically when disabled. */
  @Override
  public void disabledPeriodic() {
    LoopTimingLogger.startTiming("DisabledPeriodic");
    LoopTimingLogger.endTiming("DisabledPeriodic");
  }

  @Override
  public void disabledExit() {
    if (robotContainer.getLed().getCurrentCommand() != null)
      robotContainer.getLed().getCurrentCommand().cancel();
  }

  /** This autonomous runs the autonomous command selected by your {@link RobotContainer} class. */
  @Override
  public void autonomousInit() {
    autonomousCommand = robotContainer.getAutonomousCommand();

    // schedule the autonomous command (example)
    if (autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(autonomousCommand);
    }
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {
    LoopTimingLogger.startTiming("AutonomousPeriodic");

    LoopTimingLogger.endTiming("AutonomousPeriodic");
  }

  /** This function is called once when teleop is enabled. */
  @Override
  public void teleopInit() {
    // This makes sure that the autonomous stops running when
    // teleop starts running. If you want the autonomous to
    // continue until interrupted by another command, remove
    // this line or comment it out.
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
    }

    SuperstructureState state = RobotState.getSuperstructureTargetState();
    CommandScheduler.getInstance()
        .schedule(robotContainer.getSuperStructure().clearCommandsIfManualOverride());
    CommandScheduler.getInstance()
        .schedule(robotContainer.getSuperStructure().setStateCommand(state, "Auto End Reset"));

    // robotContainer
    // .getLed()
    // .setDefaultCommand(new TeleopLedCommand(robotContainer, robotContainer.getRobotState()));
  }

  /** This function is called periodically during operator control. */
  @Override
  public void teleopPeriodic() {
    LoopTimingLogger.startTiming("TeleopPeriodic");

    LoopTimingLogger.endTiming("TeleopPeriodic");
  }

  @Override
  public void teleopExit() {
    if (robotContainer.getLed().getCurrentCommand() != null)
      robotContainer.getLed().getCurrentCommand().cancel();
  }

  /** This function is called once when test mode is enabled. */
  @Override
  public void utilityInit() {
    // Cancels all running commands at the end of test mode.
    CommandScheduler.getInstance().cancelAll();
  }

  /** This function is called periodically during test mode. */
  @Override
  public void utilityPeriodic() {
    LoopTimingLogger.startTiming("TestPeriodic");
    // Add any test-specific code here if needed

    CommandScheduler.getInstance()
        .schedule(
            Commands.run(() -> robotContainer.getClaw().setRollerVoltage(1))
                .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance()
        .schedule(
            Commands.run(() -> robotContainer.getIntakeRoller().setRollerVoltage(1))
                .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance()
        .schedule(
            Commands.run(() -> robotContainer.getClimbRoller().setRollerVoltage(1))
                .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance()
        .schedule(
            robotContainer
                .getElevator()
                .elevatorSTOP()
                .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance()
        .schedule(
            robotContainer
                .getClimber()
                .climbSTOP()
                .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance()
        .schedule(
            robotContainer
                .getEndEffector()
                .pivotSTOP()
                .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance()
        .schedule(
            robotContainer
                .getIntakePivot()
                .pivotStop()
                .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));
    CommandScheduler.getInstance()
        .schedule(
            DriveCommands.StopDriveTrain(robotContainer.getDrive())
                .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING));

    LoopTimingLogger.endTiming("TestPeriodic");
  }

  @Override
  public void utilityExit() {
    // Cancels all running commands at the start of test mode.
    CommandScheduler.getInstance().cancelAll();
  }

  /** This function is called once when the robot is first started up. */
  @Override
  public void simulationInit() {}

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {
    LoopTimingLogger.startTiming("SimulationPeriodic");

    VirtualSubsystem.runAllSimulationPeriodic();
    VirtualSubsystem.runAllSimulationPeriodicAfterScheduler();

    LoopTimingLogger.endTiming("SimulationPeriodic");
  }

  /** AdvantageKit data receivers and replay source for the current mode, then start the logger. */
  protected void setupLogger() {
    // Set up data receivers & replay source
    switch (ConfigConstants.currentMode) {
      case REAL:
        // Running on a real robot, log to a USB stick ("/U/logs")
        String LOG_DIRECTORY = "/home/lvuser/logs";
        long MIN_FREE_SPACE = 1000000000;
        var directory = new File(LOG_DIRECTORY);
        if (!directory.exists()) {
          directory.mkdir();
        }

        // ensure that there is enough space on the roboRIO to log data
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
        Logger.addDataReceiver(new NT4Publisher());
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
  }
}
