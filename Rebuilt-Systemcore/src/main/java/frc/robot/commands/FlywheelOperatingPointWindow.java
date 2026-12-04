package frc.robot.commands;

import frc.lib.subsystems.FlywheelTuningInputs;
import java.util.ArrayDeque;

/** High-rate speed means and scheduler-rate voltage means for a settled group measurement. */
final class FlywheelOperatingPointWindow {
  record Average(double velocity, double voltage, double velocitySampleRateHz) {}

  private record Sample(double time, double[] volts) {}

  private final double duration;
  private final FlywheelAutoTuneConfig.Settling config;
  private FlywheelVelocityWindow[] velocityWindows;
  private final ArrayDeque<Sample> samples = new ArrayDeque<>();
  private double now;

  FlywheelOperatingPointWindow(FlywheelAutoTuneConfig.Settling config) {
    this.config = config;
    duration = config.windowSeconds();
  }

  // Retain every distinct CAN speed frame, including followers. Decimating speed to the
  // scheduler rate can turn periodic ripple into an apparent persistent motor disagreement.
  void add(double now, FlywheelTuningInputs[] inputs) {
    this.now = now;
    if (velocityWindows == null) {
      velocityWindows = new FlywheelVelocityWindow[inputs.length];
      for (int i = 0; i < inputs.length; i++) {
        velocityWindows[i] = new FlywheelVelocityWindow(config);
        velocityWindows[i].reset(now);
      }
    }
    double[] volts = new double[inputs.length];
    for (int i = 0; i < inputs.length; i++) {
      velocityWindows[i].add(inputs[i].timestamps, inputs[i].velocities, now);
      volts[i] = inputs[i].motorVoltage;
    }
    samples.addLast(new Sample(now, volts));
    while (samples.size() > 1 && samples.peekFirst().time() < now - duration) {
      samples.removeFirst();
    }
  }

  Average[] averages() {
    if (samples.size() < 2
        || samples.peekLast().time() - samples.peekFirst().time() < duration * 0.95) return null;
    double[] voltage = new double[samples.peekFirst().volts().length];
    Sample previous = samples.peekFirst();
    double span = samples.peekLast().time() - previous.time();
    for (Sample sample : samples) {
      double dt = sample.time() - previous.time();
      if (dt < 0 || dt > 0.1) return null;
      for (int i = 0; i < voltage.length; i++) {
        voltage[i] += dt * (previous.volts()[i] + sample.volts()[i]) / 2;
      }
      previous = sample;
    }
    Average[] averages = new Average[voltage.length];
    for (int i = 0; i < averages.length; i++) {
      var stats = velocityWindows[i].statistics();
      if (velocityWindows[i].invalidOrStale(now) || stats == null) return null;
      averages[i] = new Average(stats.mean(), voltage[i] / span, stats.rateHz());
    }
    return averages;
  }
}
