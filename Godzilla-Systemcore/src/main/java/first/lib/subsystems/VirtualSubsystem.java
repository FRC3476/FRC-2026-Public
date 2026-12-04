package first.lib.subsystems;

import java.util.LinkedHashSet;
import java.util.Set;

import first.lib.util.LoopTimingLogger;

/** Mechanisms that are intended to run periodically, independently of the CommandScheduler. */
public abstract class VirtualSubsystem implements Disablable {
  private static final Set<VirtualSubsystem> virtualMechanisms = new LinkedHashSet<>();
  protected boolean disabled = false;

  /**
   * Every mechanism that extends VirtualMechanism gets added to the list of Mechanisms that are called every robot
   * period.
   */
  public VirtualSubsystem() {
    virtualMechanisms.add(this);
    System.out.println("Connected Virtual Mechanism:" + this.getName());
  }

  private String getName() {
    return this.getClass().getSimpleName();
  }

  /** Call {@link #periodic()} on every virtual mechanism. */
  public static void runAllPeriodic() {
    virtualMechanisms.forEach(vm -> {
      if (vm.isEnabled()) {
        LoopTimingLogger.startTiming(vm.getName() + "periodic");
        vm.periodic();
        LoopTimingLogger.endTiming(vm.getName() + "periodic");
      }
    });
  }

  /** Call {@link #periodicAfterScheduler()} on every virtual mechanism. */
  public static void runAllPeriodicAfterScheduler() {
    virtualMechanisms.forEach(vm -> {
      if (vm.isEnabled()) {
        LoopTimingLogger.startTiming(vm.getName() + "periodicAfterScheduler");
        vm.periodicAfterScheduler();
        LoopTimingLogger.endTiming(vm.getName() + "periodicAfterScheduler");
      }
    });
  }

  /** Call {@link #simulationPeriodic()} on every virtual mechanism. */
  public static void runAllSimulationPeriodic() {
    virtualMechanisms.forEach(vm -> {
      if (vm.isEnabled()) {
        LoopTimingLogger.startTiming(vm.getName() + "simPeriodic");
        vm.simulationPeriodic();
        LoopTimingLogger.endTiming(vm.getName() + "simPeriodic");
      }
    });
  }

  /** Call {@link #simulationPeriodicAfterScheduler()} on every virtual mechanism. */
  public static void runAllSimulationPeriodicAfterScheduler() {
    virtualMechanisms.forEach(vm -> {
      if (vm.isEnabled()) {
        LoopTimingLogger.startTiming(vm.getName() + "simPeriodicAfterScheduler");
        vm.simulationPeriodicAfterScheduler();
        LoopTimingLogger.endTiming(vm.getName() + "simPeriodicAfterScheduler");
      }
    });
  }

  /** This method is called periodically before the command scheduler. */
  public abstract void periodic();

  /** Optional: This method is called periodically after the command scheduler. Default: no-op */
  public void periodicAfterScheduler() {}

  /** Optional: Method to run on every simulated thread update before the command scheduler. Default: no-op */
  public void simulationPeriodic() {}

  /** Optional: Method to run on every simulated thread update after the command scheduler. Default: no-op */
  public void simulationPeriodicAfterScheduler() {}

  public boolean isDisabled() {
    return disabled;
  }

  public boolean isEnabled() {
    return !disabled;
  }

  public void setDisabled(boolean disabled) {
    this.disabled = disabled;
  }
}
