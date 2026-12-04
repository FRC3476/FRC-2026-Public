package frc.lib.subsystems;

import com.ctre.phoenix6.StatusSignal;
import java.util.ArrayDeque;
import org.wpilib.system.Notifier;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.AngularVelocity;

/** Collects distinct CAN velocity frames without depending on the command scheduler's rate. */
final class FlywheelTuningSampler implements AutoCloseable {
  private record Sample(double timestamp, double velocity) {}

  private static final int CAPACITY = 4096;
  private final StatusSignal<AngularVelocity> signal;
  private final double unitsPerRotation;
  private final ArrayDeque<Sample> samples = new ArrayDeque<>();
  private final Notifier notifier;
  private boolean overflow;

  FlywheelTuningSampler(StatusSignal<AngularVelocity> signal, double unitsPerRotation) {
    // A separate cached signal prevents refresh/hasUpdated races with the main IO loop.
    this.signal = signal.clone();
    this.unitsPerRotation = unitsPerRotation;
    notifier = new Notifier(this::sample);
    notifier.setName("FlywheelTuningSampler");
    notifier.startPeriodic(0.001);
  }

  private synchronized void sample() {
    signal.refresh(false);
    if (!signal.getStatus().isOK() || !signal.hasUpdated()) return;
    if (samples.size() == CAPACITY) {
      overflow = true;
      return;
    }
    samples.addLast(
        new Sample(
            Timer.getMonotonicTimestamp() - signal.getTimestamp().getLatency(),
            signal.getValueAsDouble() * unitsPerRotation));
  }

  synchronized void drain(FlywheelTuningInputs inputs) {
    inputs.velocities = new double[samples.size()];
    inputs.timestamps = new double[samples.size()];
    int index = 0;
    for (Sample sample : samples) {
      inputs.timestamps[index] = sample.timestamp();
      inputs.velocities[index++] = sample.velocity();
    }
    inputs.sampleOverflow = overflow;
    samples.clear();
  }

  @Override
  public void close() {
    notifier.stop();
    notifier.close();
  }
}
