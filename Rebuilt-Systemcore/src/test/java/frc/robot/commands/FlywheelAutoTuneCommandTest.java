package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;

import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.FlywheelTuningInputs;
import frc.lib.subsystems.FlywheelTuningMode;
import frc.lib.subsystems.SubsystemUnit;
import frc.lib.subsystems.disabled.DisabledFlywheelIO;
import frc.lib.subsystems.motorInputs.MotorInputs;
import frc.lib.subsystems.real.FlywheelSubsystem;
import frc.lib.subsystems.real.FlywheelSubsystemConfig;
import frc.lib.subsystems.real.ServoMotorSubsystemWithFollowersConfig.FollowerConfig;
import frc.robot.Constants;
import java.util.List;
import java.util.function.DoubleUnaryOperator;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.util.Units;

class FlywheelAutoTuneCommandTest {
  private double now;
  private boolean previousDisableHAL;
  private final FakeIO leader = new FakeIO(null);
  private final FakeIO[] followers = {new FakeIO(leader), new FakeIO(leader), new FakeIO(leader)};
  private TestFlywheel flywheel;
  private FlywheelAutoTuneCommand command;
  private boolean ended;

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void setUp() {
    previousDisableHAL = Constants.disableHAL;
    Constants.disableHAL = true;
    var config = new FlywheelSubsystemConfig();
    config.name = "TestFlywheel";
    config.unit = SubsystemUnit.RADIANS;
    config.unitToRotorRatio = 2 * Math.PI;
    config.velocitySetpointTolerance = 10; // Shooter's existing readiness band, rad/s.
    config.followers =
        new FollowerConfig[] {new FollowerConfig(), new FollowerConfig(), new FollowerConfig()};
    flywheel = new TestFlywheel(config);
    command = new FlywheelAutoTuneCommand(flywheel, fastConfig(), () -> now);
  }

  @AfterEach
  void cleanUp() {
    if (!ended && flywheel.isTuning()) command.end(true);
    CommandScheduler.getInstance().unregisterSubsystem(flywheel);
    Constants.disableHAL = previousDisableHAL;
  }

  private static FlywheelAutoTuneConfig fastConfig() {
    return fastConfig(FlywheelAutoTuneConfig.forShooter());
  }

  private static FlywheelAutoTuneConfig fastConfig(FlywheelAutoTuneConfig c) {
    return new FlywheelAutoTuneConfig(
        c.minVelocity(),
        c.maxVelocity(),
        c.maxCurrentAmps(),
        c.maxSafeVelocity(),
        c.minSupplyVoltage(),
        c.absoluteError(),
        c.feedforwardErrorFraction(),
        c.validationErrorFraction(),
        90,
        12,
        10,
        c.validationVelocities(),
        new FlywheelAutoTuneConfig.Settling(0.1, 0.06, 0, 1.0, 0.4, 2, 200, 0.1),
        new FlywheelAutoTuneConfig.Settling(0.1, 0.06, 0, 1.0, 0.4, 2, 200, 0.1),
        new FlywheelAutoTuneConfig.Response(
            c.response().initialKP(), c.response().maximumKP(), 1.5, 0.5, 0.05));
  }

  /** Recorded September fixtures retain their original 400-3000 RPM coordinate system. */
  private static FlywheelAutoTuneConfig originalFeederVoltageRange() {
    var c = FlywheelAutoTuneConfig.forFeederVoltage();
    var points =
        List.of(400.0, 1500.0, 2250.0, 2750.0, 3000.0).stream()
            .map(Units::rotationsPerMinuteToRadiansPerSecond)
            .toList();
    return new FlywheelAutoTuneConfig(
        points.getFirst(),
        points.getLast(),
        c.maxCurrentAmps(),
        Units.rotationsPerMinuteToRadiansPerSecond(3300),
        c.minSupplyVoltage(),
        c.absoluteError(),
        c.feedforwardErrorFraction(),
        c.validationErrorFraction(),
        c.globalTimeoutSeconds(),
        c.maxAdjustments(),
        c.maxFeedforwardPasses(),
        points,
        c.settling(),
        c.voltageCharacterizationSettling(),
        c.response());
  }

  private void tick() {
    now += 0.02;
    flywheel.periodic();
    command.execute();
  }

  private void runToPhase(FlywheelAutoTuneCommand.Phase target) {
    for (int i = 0; i < 60001 && command.getPhase() != target && !command.isFinished(); i++) tick();
    assertEquals(target, command.getPhase(), command.getFailureReason());
  }

  private void finishRun() {
    // Production configurations allow 20 minutes; the fake clock makes that inexpensive.
    for (int i = 0; i < 60001 && !command.isFinished(); i++) tick();
    assertTrue(command.isFinished());
    command.end(false);
    ended = true;
  }

  private void useVoltagePlant() {
    useVoltagePlant(FlywheelAutoTuneConfig.forShooterVoltage());
  }

  private void useVoltagePlant(FlywheelAutoTuneConfig config) {
    command = new FlywheelVoltageAutoTuneCommand(flywheel, fastConfig(config), () -> now);
    leader.measure =
        t -> {
          if (!leader.commanded) return 0;
          double rps =
              leader.openLoop
                  ? (leader.requestedVolts + leader.appliedVoltageBias - 0.3) / 0.11
                  : (leader.gains[4]
                          + (leader.gains[6] + leader.gains[0]) * leader.target / (2 * Math.PI)
                          - 0.3)
                      / (0.11 + leader.gains[0]);
          return Math.max(0, rps) * 2 * Math.PI;
        };
  }

  @Test
  void feederVoltageTuneIncludesNormalFeedingSpeedAndUsesItsOwnRange() {
    var config = FlywheelAutoTuneConfig.forFeederVoltage();
    flywheel.flywheelConfigForTest().velocitySetpointTolerance =
        frc.robot.subsystems.feeder.FeederConstants.velocitySetpointTolerance;
    useVoltagePlant(config);
    command.initialize();
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
    assertTrue(
        leader.validationTargets.contains(
            org.wpilib.math.util.Units.rotationsPerMinuteToRadiansPerSecond(
                frc.robot.subsystems.feeder.FeederConstants.FEED_RPM)));
    assertEquals(config.validationVelocities(), leader.validationTargets);
    assertEquals(
        org.wpilib.math.util.Units.rotationsPerMinuteToRadiansPerSecond(2000),
        config.maxVelocity());
    assertEquals(
        org.wpilib.math.util.Units.rotationsPerMinuteToRadiansPerSecond(400 * 2.0 / 3.0),
        config.minVelocity(),
        1e-9);
  }

  @Test
  void voltageFitUsesMeasuredOutputAndValidatesWithoutProLicenses() {
    useVoltagePlant();
    leader.readinessFailure = "Unlicensed";
    for (var follower : followers) follower.readinessFailure = "Unlicensed";
    // Equal voltage need not produce equal current on mechanically coupled motors.
    followers[0].current = 4;
    command.initialize();
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
    assertEquals(java.util.List.of(1.0, 2.0, 3.0, 4.0), leader.voltageRequests.subList(0, 4));
    assertTrue(leader.voltageRequests.getLast() > 4.0);
    assertEquals(0.3, leader.lastCandidate[4], 1e-8);
    assertEquals(0.11, leader.lastCandidate[6], 1e-8);
    assertEquals(0.02, leader.lastCandidate[0], 1e-8);
    assertTrue(leader.validationLowSeen && leader.validationHighSeen);
    assertArrayEquals(leader.originalGains, leader.gains);
    assertFalse(leader.commanded);
    assertEquals(FlywheelTuningMode.VOLTAGE, leader.mode);
    for (var follower : followers) {
      assertEquals(FlywheelTuningMode.VOLTAGE, follower.mode);
      assertEquals(120, follower.currentLimit);
      assertTrue(follower.following);
    }
  }

  @Test
  void focVoltageTuneUsesVoltageSamplingRefinementBothStepsAndAllValidationPoints() {
    flywheel.flywheelConfigForTest().voltageFOCEnabled = true;
    useVoltagePlant();
    command.initialize();
    for (var follower : followers) assertTrue(follower.collectSamples);
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
    assertEquals(FlywheelTuningMode.VOLTAGE_FOC, leader.mode);
    assertEquals(120, leader.currentLimit);
    for (var follower : followers) {
      assertEquals(FlywheelTuningMode.VOLTAGE_FOC, follower.mode);
      assertFalse(follower.collectSamples);
      assertTrue(follower.following);
      assertEquals(120, follower.currentLimit);
    }
    assertTrue(leader.voltageRequests.getLast() > 4);
    assertTrue(
        leader.velocityRequests.stream()
            .anyMatch(r -> r.phase() == FlywheelAutoTuneCommand.Phase.KP_UP));
    assertTrue(
        leader.velocityRequests.stream()
            .anyMatch(r -> r.phase() == FlywheelAutoTuneCommand.Phase.KP_DOWN));
    assertEquals(
        FlywheelAutoTuneConfig.forShooterVoltage().validationVelocities(),
        leader.validationTargets);
    assertArrayEquals(leader.originalGains, leader.gains);
    assertFalse(leader.commanded);
  }

  @Test
  void unlicensedFocVoltageFollowerStopsBeforeAnyGroupConfigurationOrMotion() {
    flywheel.flywheelConfigForTest().voltageFOCEnabled = true;
    useVoltagePlant();
    followers[1].readinessFailure = "CAN 44: Phoenix Pro license required for VOLTAGE_FOC tuning";
    command.initialize();
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(command.getFailureReason().contains("CAN 44"));
    assertEquals(0, leader.beginCalls);
    assertEquals(0, leader.gainWrites);
    assertTrue(leader.voltageRequests.isEmpty());
    for (var follower : followers) assertEquals(0, follower.beginCalls);
  }

  @org.junit.jupiter.params.ParameterizedTest
  @org.junit.jupiter.params.provider.ValueSource(strings = {"unlicensed", "stale", "fault"})
  void lostLicenseOrUnlicensedFeatureDuringFocVoltageTuningCannotAcceptGains(String cause) {
    flywheel.flywheelConfigForTest().voltageFOCEnabled = true;
    useVoltagePlant();
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.VOLTAGE_CHARACTERIZE);
    switch (cause) {
      case "unlicensed" -> followers[0].proLicensed = false;
      case "stale" -> followers[0].proLicenseVerified = false;
      case "fault" -> followers[0].unlicensedFeatureInUse = true;
    }
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(command.getFailureReason().contains("Motor 1 Phoenix Pro license"));
    assertEquals(0, leader.gainWrites);
    assertArrayEquals(leader.originalGains, leader.gains);
    assertFalse(leader.commanded);
  }

  @Test
  void voltageTuningDoesNotImposeTheFormerFortyTwoAmpAbort() {
    useVoltagePlant();
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.VOLTAGE_CHARACTERIZE);
    leader.current = 43;
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
    assertFalse(leader.commanded);
  }

  @Test
  void voltageTuningLeavesEveryMotorsCurrentConfigurationAlone() {
    useVoltagePlant();
    command.initialize();
    assertEquals(120, leader.currentLimit);
    for (var follower : followers) assertEquals(120, follower.currentLimit);
    command.end(true);
    ended = true;
    assertEquals(120, leader.currentLimit);
    for (var follower : followers) assertEquals(120, follower.currentLimit);
  }

  @Test
  void feederVoltageStepsUseTwelveVoltAuthorityWhileTheSweepStopsNearOperatingSpeed() {
    useVoltagePlant(FlywheelAutoTuneConfig.forFeederVoltage());
    leader.voltageLimit = 12;
    for (var follower : followers) follower.voltageLimit = 12;
    command.initialize();
    assertEquals(12, leader.requestedVoltageLimit);
    for (var follower : followers) assertEquals(12, follower.requestedVoltageLimit);
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
    assertTrue(leader.voltageRequests.getLast() < 8);
    assertEquals(120, leader.currentLimit);
  }

  @Test
  void characterizationRespectsTheMostRestrictiveLiveFollowerVoltageLimit() {
    useVoltagePlant();
    leader.voltageLimit = 12;
    leader.measure =
        t ->
            leader.commanded
                ? Math.max(0, (leader.requestedVolts + leader.appliedVoltageBias - 0.3) / 0.17)
                    * 2
                    * Math.PI
                : 0;
    command.initialize();
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(command.getFailureReason().contains("did not cover"), command.getFailureReason());
    assertTrue(leader.voltageRequests.stream().allMatch(v -> v <= 7.2));
    assertEquals(0, leader.gainWrites);
    assertArrayEquals(leader.originalGains, leader.gains);
  }

  @Test
  void recordedBrakingTransientDoesNotAbortBeforeTheVelocityLoopCanSettle() {
    useVoltagePlant();
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.KP_PREPARE);
    leader.currentLimit = 40;
    leader.current = -42.18;
    tick();
    assertFalse(command.isFinished(), command.getFailureReason());
    leader.current = 1;
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
    assertFalse(leader.commanded);
    assertArrayEquals(leader.originalGains, leader.gains);
  }

  @Test
  void voltageFitStillRejectsASteadyPointAtAnExistingControllerCurrentLimit() {
    useVoltagePlant();
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.VOLTAGE_CHARACTERIZE);
    leader.currentLimit = 40;
    leader.current = 39;
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(
        command.getFailureReason().contains("saturated at the measurement point"),
        command.getFailureReason());
    assertTrue(command.getFailureReason().contains("during VOLTAGE_CHARACTERIZE"));
    assertTrue(
        command.getFailureReason().contains("stator current=39.00 A >= 38.00 A (95% of 40.00 A"),
        command.getFailureReason());
    assertEquals(0, leader.gainWrites);
  }

  @Test
  void noisyOpenLoopMeansCanBeCharacterizedBeforeStrictClosedLoopValidation() {
    useVoltagePlant();
    command =
        new FlywheelVoltageAutoTuneCommand(
            flywheel, FlywheelAutoTuneConfig.forShooterVoltage(), () -> now);
    leader.measurementNoise =
        t -> leader.openLoop ? 30 * (2 * Math.PI / 60) * Math.sin(2 * Math.PI * 7 * t) : 0;
    for (int i = 0; i < followers.length; i++) {
      double phaseOffset = i + 1;
      followers[i].measurementNoise =
          t ->
              leader.openLoop
                  ? 30 * (2 * Math.PI / 60) * Math.sin(2 * Math.PI * 7 * t + phaseOffset)
                  : 0;
    }
    command.initialize();
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
    assertEquals(0.3, leader.lastCandidate[4], 0.005);
    assertEquals(0.11, leader.lastCandidate[6], 0.0005);
    assertEquals(
        FlywheelAutoTuneConfig.forShooterVoltage().validationVelocities(),
        leader.validationTargets);
  }

  @Test
  void stableMeanWithInitialRippleCanReachTheProportionalStepTest() {
    useVoltagePlant();
    command =
        new FlywheelVoltageAutoTuneCommand(
            flywheel, FlywheelAutoTuneConfig.forShooterVoltage(), () -> now);
    leader.measurementNoise =
        t ->
            command.getPhase() == FlywheelAutoTuneCommand.Phase.KP_PREPARE
                ? 20 * (2 * Math.PI / 60) * Math.sin(2 * Math.PI * 10 * t)
                : 0;
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.KP_UP);
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
  }

  @Test
  void baselineRippleWithinTheOperatingBandDoesNotForceHigherProportionalGains() {
    useVoltagePlant();
    command =
        new FlywheelVoltageAutoTuneCommand(
            flywheel, FlywheelAutoTuneConfig.forShooterVoltage(), () -> now);
    leader.measurementNoise =
        t -> leader.commanded ? 20 * (2 * Math.PI / 60) * Math.sin(2 * Math.PI * 10 * t) : 0;
    command.initialize();
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
    assertEquals(0.02, leader.lastCandidate[0], 1e-9);
    assertEquals(
        FlywheelAutoTuneConfig.forShooterVoltage().validationVelocities(),
        leader.validationTargets);
    assertArrayEquals(leader.originalGains, leader.gains);
  }

  @Test
  void recordedFeederStepRemainsInProgressAtTheFormerFalseOvershoot() throws Exception {
    useVoltagePlant(originalFeederVoltageRange());
    flywheel.flywheelConfigForTest().velocitySetpointTolerance = 20;
    command = new FlywheelVoltageAutoTuneCommand(flywheel, originalFeederVoltageRange(), () -> now);
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.KP_UP);
    double start = now;
    double peakRPM = 0;
    // Replay every original high-rate sample. Other motor telemetry remains the fake plant;
    // this checks the abort decision, not hardware agreement or a complete successful tune.
    try (var reader =
        new java.io.BufferedReader(
            new java.io.InputStreamReader(
                getClass().getResourceAsStream("/flywheel/feeder-step-readiness.csv"),
                java.nio.charset.StandardCharsets.UTF_8))) {
      reader.readLine();
      for (String line; (line = reader.readLine()) != null; ) {
        String[] fields = line.split(",");
        now = start + Double.parseDouble(fields[0]);
        double rpm = Double.parseDouble(fields[1]);
        peakRPM = Math.max(peakRPM, rpm);
        flywheel.periodic();
        var input = flywheel.getTuningInputs()[0];
        input.velocity = rpm * 2 * Math.PI / 60;
        input.timestamps = new double[] {now};
        input.velocities = new double[] {input.velocity};
        command.execute();
        assertEquals(
            FlywheelAutoTuneCommand.Phase.KP_UP, command.getPhase(), command.getFailureReason());
      }
    }
    assertEquals(3146.1328125, peakRPM, 1e-6);
    assertFalse(command.wasSuccessful()); // The recorded run ended before confirmation finished.
  }

  @Test
  void feederRippleWithinReadinessCanPassBothStepsWithAnAccurateMean() {
    useVoltagePlant(FlywheelAutoTuneConfig.forFeederVoltage());
    flywheel.flywheelConfigForTest().velocitySetpointTolerance = 20;
    leader.measurementNoise =
        t ->
            command.getPhase() == FlywheelAutoTuneCommand.Phase.KP_UP
                    || command.getPhase() == FlywheelAutoTuneCommand.Phase.KP_DOWN
                ? 150 * (2 * Math.PI / 60) * Math.sin(2 * Math.PI * 50 * t)
                : 0;
    command.initialize();
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
    assertEquals(0.02, leader.lastCandidate[0], 1e-9);
    assertArrayEquals(leader.originalGains, leader.gains);
  }

  @Test
  void feederUpwardOvershootAtEveryGainExhaustsTheBoundsWithoutAccepting() {
    // Above the readiness allowance, below the reduced 2,200 RPM absolute speed guard.
    assertFeederOvershootAborts(FlywheelAutoTuneCommand.Phase.KP_UP, 195);
  }

  @Test
  void feederDownwardOvershootAtEveryGainExhaustsTheBoundsWithoutAccepting() {
    assertFeederOvershootAborts(FlywheelAutoTuneCommand.Phase.KP_DOWN, -200);
  }

  private void assertFeederOvershootAborts(FlywheelAutoTuneCommand.Phase phase, double errorRPM) {
    useVoltagePlant(FlywheelAutoTuneConfig.forFeederVoltage());
    flywheel.flywheelConfigForTest().velocitySetpointTolerance = 20;
    leader.measurementNoise = t -> command.getPhase() == phase ? errorRPM * (2 * Math.PI / 60) : 0;
    command.initialize();
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(command.getFailureReason().contains("Step overshoot"), command.getFailureReason());
    assertTrue(command.getFailureReason().contains(phase.name()));
    assertTrue(command.getFailureReason().contains("allowance=191.0 RPM"));
    assertEquals(0.32, leader.lastCandidate[0], 1e-9);
    assertFalse(leader.commanded);
    assertArrayEquals(leader.originalGains, leader.gains);
  }

  @Test
  void voltageOvershootRejectsOneTrialThenRetestsBothStepsAndAllPoints() {
    var config = FlywheelAutoTuneConfig.forFeederVoltage();
    useVoltagePlant(config);
    flywheel.flywheelConfigForTest().velocitySetpointTolerance = 20;
    leader.measurementNoise =
        t ->
            command.getPhase() == FlywheelAutoTuneCommand.Phase.KP_UP && leader.gains[0] == 0.02
                ? 195 * (2 * Math.PI / 60)
                : 0;
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.KP_RETRY_STOP);
    assertFalse(leader.commanded);
    assertFalse(command.wasSuccessful());
    for (var follower : followers) assertFalse(follower.following);
    runToPhase(FlywheelAutoTuneCommand.Phase.KP_PREPARE);
    assertEquals(0.03, leader.lastCandidate[0], 1e-9);
    for (var follower : followers) assertTrue(follower.following);
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
    var requests = leader.velocityRequests.stream().filter(r -> r.kP() == 0.03).toList();
    assertEquals(FlywheelAutoTuneCommand.Phase.KP_PREPARE, requests.get(0).phase());
    assertEquals(FlywheelAutoTuneCommand.Phase.KP_UP, requests.get(1).phase());
    assertEquals(FlywheelAutoTuneCommand.Phase.KP_DOWN, requests.get(2).phase());
    assertEquals(
        config.validationVelocities(),
        requests.stream()
            .filter(r -> r.phase() == FlywheelAutoTuneCommand.Phase.VALIDATE)
            .map(VelocityRequest::target)
            .toList());
    assertArrayEquals(leader.originalGains, leader.gains);
  }

  @Test
  void recordedFeederOvershootStopsTheTrialAndKeepsTheBoundedSearchAvailable() throws Exception {
    useVoltagePlant(originalFeederVoltageRange());
    flywheel.flywheelConfigForTest().velocitySetpointTolerance = 20;
    command = new FlywheelVoltageAutoTuneCommand(flywheel, originalFeederVoltageRange(), () -> now);
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.KP_UP);
    double start = now;
    try (var reader =
        new java.io.BufferedReader(
            new java.io.InputStreamReader(
                getClass().getResourceAsStream("/flywheel/feeder-step-overshoot-2026-09-30.csv"),
                java.nio.charset.StandardCharsets.UTF_8))) {
      reader.readLine();
      for (String line; (line = reader.readLine()) != null; ) {
        String[] fields = line.split(",");
        now = start + Double.parseDouble(fields[0]);
        double velocity = Double.parseDouble(fields[1]) * 2 * Math.PI / 60;
        flywheel.periodic();
        var input = flywheel.getTuningInputs()[0];
        input.velocity = velocity;
        input.timestamps = new double[] {now};
        input.velocities = new double[] {velocity};
        command.execute();
        if (command.getPhase() != FlywheelAutoTuneCommand.Phase.KP_UP) break;
      }
    }
    assertEquals(
        FlywheelAutoTuneCommand.Phase.KP_RETRY_STOP,
        command.getPhase(),
        command.getFailureReason());
    assertFalse(leader.commanded);
    assertFalse(command.isFinished());
    assertFalse(command.wasSuccessful());
    assertEquals(0.02, leader.lastCandidate[0], 1e-9);
    // The recorded trace ends at the original abort. It proves trial rejection/retry entry,
    // not that another gain or the whole hardware tuning sequence will pass.
  }

  @Test
  void rejectedVoltageTrialCannotRestartWhileTheMechanismStillSpins() {
    useVoltagePlant(FlywheelAutoTuneConfig.forFeederVoltage());
    flywheel.flywheelConfigForTest().velocitySetpointTolerance = 20;
    leader.measurementNoise =
        t ->
            command.getPhase() == FlywheelAutoTuneCommand.Phase.KP_UP
                ? 195 * (2 * Math.PI / 60)
                : 0;
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.KP_RETRY_STOP);
    var ideal = leader.measure;
    leader.measure =
        t ->
            command.getPhase() == FlywheelAutoTuneCommand.Phase.KP_RETRY_STOP
                ? 100 * 2 * Math.PI / 60
                : ideal.applyAsDouble(t);
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(command.getFailureReason().contains("did not stop"));
    assertEquals(0.02, leader.lastCandidate[0], 1e-9);
    assertArrayEquals(leader.originalGains, leader.gains);
  }

  @Test
  void rejectedVoltageTrialCannotContinueAfterAFailedNeutralRequest() {
    useVoltagePlant(FlywheelAutoTuneConfig.forFeederVoltage());
    flywheel.flywheelConfigForTest().velocitySetpointTolerance = 20;
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.KP_UP);
    followers[0].failStop = true;
    leader.measurementNoise = t -> 195 * (2 * Math.PI / 60);
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(command.getFailureReason().contains("Could not stop all motors"));
    assertEquals(0.02, leader.lastCandidate[0], 1e-9);
    assertFalse(leader.commanded);
  }

  @Test
  void rejectedVoltageTrialCannotRestartWithAFailedFollowerRequest() {
    useVoltagePlant(FlywheelAutoTuneConfig.forFeederVoltage());
    flywheel.flywheelConfigForTest().velocitySetpointTolerance = 20;
    leader.measurementNoise =
        t ->
            command.getPhase() == FlywheelAutoTuneCommand.Phase.KP_UP
                ? 195 * (2 * Math.PI / 60)
                : 0;
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.KP_RETRY_STOP);
    followers[0].failFollow = true;
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(command.getFailureReason().contains("Could not restore followers"));
    assertEquals(0.02, leader.lastCandidate[0], 1e-9);
    assertFalse(leader.commanded);
    assertArrayEquals(leader.originalGains, leader.gains);
  }

  @Test
  void feederReadinessAllowanceDoesNotAcceptAnInaccurateMean() {
    useVoltagePlant(FlywheelAutoTuneConfig.forFeederVoltage());
    flywheel.flywheelConfigForTest().velocitySetpointTolerance = 20;
    leader.measurementNoise =
        t ->
            command.getPhase() == FlywheelAutoTuneCommand.Phase.KP_UP
                ? 100 * (2 * Math.PI / 60)
                : 0;
    command.initialize();
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(command.getFailureReason().contains("search bounds"), command.getFailureReason());
    assertTrue(command.getFailureReason().contains("mean error=100.0/20.0 RPM"));
    assertArrayEquals(leader.originalGains, leader.gains);
  }

  @Test
  void repeatedExcursionsOutsideReadinessCannotHideBehindAnAccurateMean() {
    useVoltagePlant();
    command =
        new FlywheelVoltageAutoTuneCommand(
            flywheel, FlywheelAutoTuneConfig.forShooterVoltage(), () -> now);
    leader.measurementNoise =
        t ->
            command.getPhase() == FlywheelAutoTuneCommand.Phase.KP_UP && (t * 10) % 1 < 0.04
                ? 100 * (2 * Math.PI / 60)
                : 0;
    command.initialize();
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(
        command.getFailureReason().contains("step-response criterion"), command.getFailureReason());
    assertTrue(command.getFailureReason().contains("max sample error=100.0/95.5 RPM"));
    assertEquals(0.32, leader.lastCandidate[0], 1e-9);
    assertArrayEquals(leader.originalGains, leader.gains);
  }

  @Test
  void invalidReadinessToleranceCannotStartVoltageTuning() {
    useVoltagePlant();
    flywheel.flywheelConfigForTest().velocitySetpointTolerance = Double.NaN;
    command.initialize();
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(command.getFailureReason().contains("readiness tolerance"));
    assertEquals(0, leader.beginCalls);
    assertEquals(0, leader.velocityWrites);
  }

  @Test
  void repeatedLargeSpeedSwingsStillAbortAndRestoreTheWholeGroup() {
    useVoltagePlant();
    command =
        new FlywheelVoltageAutoTuneCommand(
            flywheel, FlywheelAutoTuneConfig.forShooterVoltage(), () -> now);
    leader.measurementNoise =
        t ->
            command.getPhase() == FlywheelAutoTuneCommand.Phase.KP_UP
                ? 100 * (2 * Math.PI / 60) * Math.sin(2 * Math.PI * 10 * t)
                : 0;
    command.initialize();
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(
        command.getFailureReason().contains("Oscillation detected"), command.getFailureReason());
    assertTrue(command.getFailureReason().contains("KP_UP at kP=0.02000"));
    assertTrue(command.getFailureReason().contains("191.0 RPM"));
    assertArrayEquals(leader.originalGains, leader.gains);
    assertFalse(leader.commanded);
    for (var follower : followers) {
      assertArrayEquals(follower.originalGains, follower.gains);
      assertTrue(follower.following);
    }
  }

  @Test
  void supplyVoltageFailureReportsTheMotorPhaseAndMeasuredThreshold() {
    useVoltagePlant();
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.KP_UP);
    leader.supplyVoltage = 8.95;
    finishRun();
    assertFalse(command.wasSuccessful());
    assertEquals(
        "Motor 0 supply voltage below tuning minimum during KP_UP: 8.95 V < 9.00 V",
        command.getFailureReason());
    assertArrayEquals(leader.originalGains, leader.gains);
    assertFalse(leader.commanded);
  }

  @Test
  void characterizationScalesFollowerAgreementByMeasuredSpeedWithoutASpeedTarget() {
    useVoltagePlant(FlywheelAutoTuneConfig.forFeederVoltage());
    // Recorded 3 V feeder means were 1461.8317 and 1474.1035 RPM. Their 12.27 RPM
    // difference exceeds the 10 RPM floor but is inside 2% of the measured speed.
    double recordedDifference = (1474.1035153106814 - 1461.8317196962794) * 2 * Math.PI / 60;
    followers[0].measurementNoise =
        t -> leader.openLoop && leader.requestedVolts == 3 ? -recordedDifference : 0;
    command.initialize();
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
    assertEquals(java.util.List.of(1.0, 2.0, 3.0, 4.0), leader.voltageRequests.subList(0, 4));
  }

  private void addClosedLoopModelResidual(double volts) {
    var idealPlant = leader.measure;
    leader.measure =
        t ->
            idealPlant.applyAsDouble(t)
                - (leader.commanded && !leader.openLoop
                    ? volts / (0.11 + leader.gains[0]) * 2 * Math.PI
                    : 0);
  }

  @Test
  void boundedProportionalSearchCorrectsSmallSteadyModelErrorBeforeTestingBothSteps() {
    useVoltagePlant();
    addClosedLoopModelResidual(0.04);
    command.initialize();
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
    assertTrue(leader.lastCandidate[0] > 0.02 && leader.lastCandidate[0] <= 0.32);
    assertEquals(
        FlywheelAutoTuneConfig.forShooterVoltage().validationVelocities(),
        leader.validationTargets);
  }

  @Test
  void correctableModelErrorAboveTheFormerFitCutoffStillRequiresFullVelocityValidation() {
    useVoltagePlant();
    addClosedLoopModelResidual(0.4);
    command.initialize();
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
    // The open-loop fit is exact, but closed-loop operation has an extra 0.4 V loss.
    // A physical refinement can correct it; its residual against the original sweep
    // exceeds the old 0.15 V cutoff and is now a diagnostic rather than a veto.
    assertTrue(leader.lastCandidate[4] - 0.3 > 0.15);
    var checked =
        leader.velocityRequests.stream()
            .filter(r -> r.kP() == leader.lastCandidate[0])
            .filter(r -> r.phase() != FlywheelAutoTuneCommand.Phase.VOLTAGE_FEEDFORWARD_REFINE)
            .toList();
    assertEquals(FlywheelAutoTuneCommand.Phase.KP_PREPARE, checked.get(0).phase());
    assertEquals(FlywheelAutoTuneCommand.Phase.KP_UP, checked.get(1).phase());
    assertEquals(FlywheelAutoTuneCommand.Phase.KP_DOWN, checked.get(2).phase());
    assertEquals(
        FlywheelAutoTuneConfig.forShooterVoltage().validationVelocities(),
        checked.stream()
            .filter(r -> r.phase() == FlywheelAutoTuneCommand.Phase.VALIDATE)
            .map(VelocityRequest::target)
            .toList());
    assertArrayEquals(leader.originalGains, leader.gains);
    assertFalse(leader.commanded);
  }

  @Test
  void recordedPartialSweepCanReachIndependentVelocityTestsInsteadOfFailingItsResidual()
      throws Exception {
    var config = originalFeederVoltageRange();
    useVoltagePlant(config);
    flywheel.flywheelConfigForTest().velocitySetpointTolerance = 20;
    leader.appliedVoltageBias = 0;
    double[] recordedRps;
    try (var reader =
        new java.io.BufferedReader(
            new java.io.InputStreamReader(
                getClass().getResourceAsStream("/flywheel/feeder-fit-residual-2026-09-30.csv"),
                java.nio.charset.StandardCharsets.UTF_8))) {
      recordedRps =
          reader
              .lines()
              .skip(1)
              .mapToDouble(line -> Double.parseDouble(line.split(",")[1]))
              .toArray();
    }
    var ideal = leader.measure;
    leader.measure =
        t -> {
          if (leader.commanded && leader.openLoop) {
            int index = (int) Math.round(leader.requestedVolts) - 1;
            if (leader.requestedVolts == 4.25) index = 4;
            else if (leader.requestedVolts > 4) return ideal.applyAsDouble(t);
            return recordedRps[index] * 2 * Math.PI;
          }
          return ideal.applyAsDouble(t);
        };
    // Replay only the recorded characterization means. Later plateaus, all
    // follower telemetry, and the closed-loop plant are explicitly synthetic.
    command.initialize();
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
    assertEquals(java.util.List.of(1.0, 2.0, 3.0, 4.0, 4.25), leader.voltageRequests.subList(0, 5));
    assertTrue(leader.voltageRequests.getLast() > 4.25);
    assertEquals(config.validationVelocities(), leader.validationTargets);
    assertTrue(
        leader.velocityRequests.stream()
            .anyMatch(r -> r.phase() == FlywheelAutoTuneCommand.Phase.KP_UP));
    assertTrue(
        leader.velocityRequests.stream()
            .anyMatch(r -> r.phase() == FlywheelAutoTuneCommand.Phase.KP_DOWN));
    assertArrayEquals(leader.originalGains, leader.gains);
    assertFalse(leader.commanded);
  }

  @Test
  void recordedSizeLowSpeedResidualIsRefinedBeforeSearchingAndValidatingP() {
    useVoltagePlant(FlywheelAutoTuneConfig.forFeederVoltage());
    flywheel.flywheelConfigForTest().velocitySetpointTolerance = 20;
    // The Sept 30 run missed 400 RPM by 11.63 RPM at P=0.32. This voltage bias
    // produces that same error size in the fake plant, within the measured-fit budget.
    addClosedLoopModelResidual(-11.633984375 / 60 * (0.11 + 0.32));
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.VOLTAGE_FEEDFORWARD_REFINE);
    assertEquals(0.32, leader.lastCandidate[0], 1e-9);
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
    assertTrue(leader.lastCandidate[4] < 0.3);
    double acceptedP = leader.lastCandidate[0];
    assertTrue(acceptedP >= 0.02 && acceptedP <= 0.32);
    var acceptedRequests =
        leader.velocityRequests.stream()
            .filter(
                r ->
                    r.kP() == acceptedP
                        && (r.phase() == FlywheelAutoTuneCommand.Phase.KP_PREPARE
                            || r.phase() == FlywheelAutoTuneCommand.Phase.KP_UP
                            || r.phase() == FlywheelAutoTuneCommand.Phase.KP_DOWN
                            || r.phase() == FlywheelAutoTuneCommand.Phase.VALIDATE))
            .toList();
    assertEquals(FlywheelAutoTuneCommand.Phase.KP_PREPARE, acceptedRequests.get(0).phase());
    assertEquals(FlywheelAutoTuneCommand.Phase.KP_UP, acceptedRequests.get(1).phase());
    assertEquals(FlywheelAutoTuneCommand.Phase.KP_DOWN, acceptedRequests.get(2).phase());
    assertEquals(
        FlywheelAutoTuneConfig.forFeederVoltage().validationVelocities(),
        acceptedRequests.stream()
            .filter(r -> r.phase() == FlywheelAutoTuneCommand.Phase.VALIDATE)
            .map(VelocityRequest::target)
            .toList());
    assertArrayEquals(leader.originalGains, leader.gains);
  }

  @Test
  void operatingRangeRefinementBalancesRecordedSizeLowAndIntermediateResiduals() {
    var config = FlywheelAutoTuneConfig.forFeederVoltage();
    useVoltagePlant(config);
    flywheel.flywheelConfigForTest().velocitySetpointTolerance = 20;
    var ideal = leader.measure;
    // Synthetic speed-dependent loss, scaled to the two observed Sept 30 failures.
    // A low-only intercept correction improves the 11.63 RPM low-speed miss but
    // increases the intermediate bias to about the observed 15.29 RPM miss.
    double lowLoss = -11.633984375 / 60 * (0.11 + 0.32);
    double middleLoss = 15.28552827381018 / 60 * (0.11 + 0.32) - 0.0334720833333337;
    double highLoss = 20.15 / 60 * (0.11 + 0.32) - 0.0334720833333337;
    leader.measure =
        t -> {
          double speed = ideal.applyAsDouble(t);
          if (!leader.commanded || leader.openLoop) return speed;
          double rpm = leader.target * 60 / (2 * Math.PI);
          double loss =
              rpm <= 1500
                  ? lowLoss + (middleLoss - lowLoss) * (rpm - 400) / (1500 - 400)
                  : middleLoss + (highLoss - middleLoss) * (rpm - 1500) / (3000 - 1500);
          return speed - loss / (0.11 + leader.gains[0]) * 2 * Math.PI;
        };
    command.initialize();
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
    var probes =
        leader.velocityRequests.stream()
            .filter(r -> r.phase() == FlywheelAutoTuneCommand.Phase.VOLTAGE_FEEDFORWARD_REFINE)
            .toList();
    assertTrue(probes.size() >= 3 * config.validationVelocities().size());
    for (int i = 0; i < probes.size(); i++) {
      assertEquals(0.32, probes.get(i).kP(), 1e-9);
      assertEquals(
          config.validationVelocities().get(i % config.validationVelocities().size()),
          probes.get(i).target());
    }
    // Refinement never accepts its probe P or substitutes for independent dynamic checks.
    var searches =
        leader.velocityRequests.stream()
            .filter(r -> r.phase() == FlywheelAutoTuneCommand.Phase.KP_PREPARE)
            .toList();
    assertEquals(0.02, searches.get(0).kP(), 1e-9);
    double acceptedP = leader.lastCandidate[0];
    assertTrue(acceptedP >= 0.02 && acceptedP <= 0.32);
    var accepted =
        leader.velocityRequests.stream()
            .filter(
                r ->
                    r.kP() == acceptedP
                        && r.phase() != FlywheelAutoTuneCommand.Phase.VOLTAGE_FEEDFORWARD_REFINE)
            .toList();
    assertEquals(FlywheelAutoTuneCommand.Phase.KP_PREPARE, accepted.get(0).phase());
    assertEquals(FlywheelAutoTuneCommand.Phase.KP_UP, accepted.get(1).phase());
    assertEquals(FlywheelAutoTuneCommand.Phase.KP_DOWN, accepted.get(2).phase());
    assertEquals(
        config.validationVelocities(),
        accepted.stream()
            .filter(r -> r.phase() == FlywheelAutoTuneCommand.Phase.VALIDATE)
            .map(VelocityRequest::target)
            .toList());
    assertArrayEquals(leader.originalGains, leader.gains);
    assertFalse(leader.commanded);
  }

  @Test
  void uncorrectableIntermediateResidualExhaustsRefinementWithoutAnyDynamicAcceptance() {
    var config = FlywheelAutoTuneConfig.forFeederVoltage();
    useVoltagePlant(config);
    flywheel.flywheelConfigForTest().velocitySetpointTolerance = 20;
    var ideal = leader.measure;
    double intermediate = org.wpilib.math.util.Units.rotationsPerMinuteToRadiansPerSecond(1500);
    leader.measure =
        t ->
            ideal.applyAsDouble(t)
                - (leader.commanded && !leader.openLoop && leader.target == intermediate
                    ? 0.2 / (0.11 + leader.gains[0]) * 2 * Math.PI
                    : 0);
    command.initialize();
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(
        command.getFailureReason().contains("feedforward pass limit"), command.getFailureReason());
    assertTrue(leader.validationTargets.isEmpty());
    assertFalse(
        leader.velocityRequests.stream()
            .anyMatch(r -> r.phase() == FlywheelAutoTuneCommand.Phase.KP_UP));
    assertArrayEquals(leader.originalGains, leader.gains);
    assertFalse(leader.commanded);
  }

  @Test
  void intermediateValidationErrorRetriesBothStepsAndEveryPointAtTheAcceptedGain() {
    var config = FlywheelAutoTuneConfig.forFeederVoltage();
    useVoltagePlant(config);
    flywheel.flywheelConfigForTest().velocitySetpointTolerance = 20;
    var ideal = leader.measure;
    double intermediate = org.wpilib.math.util.Units.rotationsPerMinuteToRadiansPerSecond(1500);
    leader.measure =
        t ->
            ideal.applyAsDouble(t)
                + (command.getPhase() == FlywheelAutoTuneCommand.Phase.VALIDATE
                        && leader.commanded
                        && !leader.openLoop
                        && leader.target == intermediate
                    // About 31 RPM error at P=0.02, like the recorded 1,500 RPM failure.
                    ? 0.068 / (0.11 + leader.gains[0]) * 2 * Math.PI
                    : 0);
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.VALIDATE);
    // A passing endpoint test at P=0.02 must not prevent searching the remaining P bounds.
    assertEquals(0.02, leader.lastCandidate[0], 1e-9);
    runToPhase(FlywheelAutoTuneCommand.Phase.KP_PREPARE);
    assertEquals(0.03, leader.lastCandidate[0], 1e-9);
    assertFalse(command.wasSuccessful());
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
    double acceptedP = leader.lastCandidate[0];
    assertEquals(0.2278125, acceptedP, 1e-9);
    assertEquals(0.3, leader.lastCandidate[4], 1e-8);
    assertEquals(0.11, leader.lastCandidate[6], 1e-8);
    var acceptedRequests =
        leader.velocityRequests.stream().filter(r -> r.kP() == acceptedP).toList();
    assertEquals(FlywheelAutoTuneCommand.Phase.KP_PREPARE, acceptedRequests.get(0).phase());
    assertEquals(FlywheelAutoTuneCommand.Phase.KP_UP, acceptedRequests.get(1).phase());
    assertEquals(FlywheelAutoTuneCommand.Phase.KP_DOWN, acceptedRequests.get(2).phase());
    assertEquals(
        config.validationVelocities(),
        acceptedRequests.stream()
            .filter(r -> r.phase() == FlywheelAutoTuneCommand.Phase.VALIDATE)
            .map(VelocityRequest::target)
            .toList());
    assertArrayEquals(leader.originalGains, leader.gains);
  }

  @Test
  void intermediateValidationErrorAtMaximumPRejectsAllCandidatesAndRestores() {
    useVoltagePlant(FlywheelAutoTuneConfig.forFeederVoltage());
    flywheel.flywheelConfigForTest().velocitySetpointTolerance = 20;
    double intermediate = org.wpilib.math.util.Units.rotationsPerMinuteToRadiansPerSecond(1500);
    var ideal = leader.measure;
    // A persistent in-band but inaccurate mean must not be accepted by exhausting the search.
    leader.measure =
        t ->
            ideal.applyAsDouble(t)
                + (command.getPhase() == FlywheelAutoTuneCommand.Phase.VALIDATE
                        && leader.commanded
                        && !leader.openLoop
                        && leader.target == intermediate
                    ? 32 * 2 * Math.PI / 60
                    : 0);
    command.initialize();
    finishRun();
    assertFalse(command.wasSuccessful());
    assertEquals(0.32, leader.lastCandidate[0], 1e-9);
    assertTrue(command.getFailureReason().contains("Validation failed at 1500.0 RPM"));
    assertTrue(command.getFailureReason().contains("mean error=32.0/15.0 RPM"));
    assertTrue(command.getFailureReason().contains("proportional-gain search limit reached"));
    assertFalse(leader.commanded);
    assertArrayEquals(leader.originalGains, leader.gains);
    for (var follower : followers) {
      assertArrayEquals(follower.originalGains, follower.gains);
      assertTrue(follower.following);
    }
  }

  @Test
  void characterizationTimeoutReportsVoltageAndMeasuredSettlingCriteria() {
    useVoltagePlant();
    leader.measurementNoise = t -> leader.openLoop ? 10 * Math.sin(2 * Math.PI * 50 * t) : 0;
    command.initialize();
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(command.getFailureReason().contains("at 1.0 V"), command.getFailureReason());
    assertTrue(command.getFailureReason().contains("ripple="));
    assertTrue(command.getFailureReason().contains("drift="));
    assertArrayEquals(leader.originalGains, leader.gains);
  }

  @Test
  void voltageFollowerMismatchCannotQualifyForTheFit() {
    useVoltagePlant();
    followers[1].voltageOffset = -0.5;
    command.initialize();
    finishRun();
    assertTrue(command.getFailureReason().contains("Follower 2"), command.getFailureReason());
    assertFalse(command.wasSuccessful());
  }

  @Test
  void failedVoltageWriteStopsTheRunBeforeFitting() {
    useVoltagePlant();
    leader.failVoltageWrite = true;
    command.initialize();
    finishRun();
    assertTrue(command.getFailureReason().contains("rejected characterization"));
    assertEquals(0, leader.gainWrites);
    assertEquals(120, leader.currentLimit);
  }

  @Test
  void noMotionAtAnyVoltageDoesNotProduceGains() {
    useVoltagePlant();
    leader.measure = t -> 0;
    command.initialize();
    finishRun();
    assertTrue(command.getFailureReason().contains("Too few moving"), command.getFailureReason());
    assertFalse(command.wasSuccessful());
    assertEquals(0, leader.gainWrites);
  }

  @Test
  void voltageCharacterizationInterruptionRestoresEveryMotor() {
    useVoltagePlant();
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.VOLTAGE_CHARACTERIZE);
    command.end(true);
    ended = true;
    assertFalse(leader.commanded);
    assertEquals(120, leader.currentLimit);
    assertTrue(flywheel.prespinInhibited);
    assertFalse(command.wasSuccessful());
    for (var follower : followers) assertEquals(120, follower.currentLimit);
  }

  @Test
  void voltageCandidateStillRequiresEveryValidationPointToPass() {
    useVoltagePlant();
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.VALIDATE);
    var ideal = leader.measure;
    leader.measure =
        t ->
            command.getPhase() == FlywheelAutoTuneCommand.Phase.VALIDATE
                ? leader.target * 0.8
                : ideal.applyAsDouble(t);
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(
        command.getFailureReason().contains("Validation failed"), command.getFailureReason());
    assertArrayEquals(leader.originalGains, leader.gains);
  }

  @Test
  void unlicensedMotorsAbortBeforeAnyMotorIsConfiguredOrCommanded() {
    leader.readinessFailure = "CAN 40: Phoenix Pro license required";
    followers[1].readinessFailure = "CAN 44: Phoenix Pro license required";
    command.initialize();
    assertTrue(command.isFinished());
    assertTrue(command.getFailureReason().contains("CAN 40"));
    assertTrue(command.getFailureReason().contains("CAN 44"));
    assertEquals(0, leader.beginCalls);
    assertEquals(0, leader.gainWrites);
    assertEquals(0, leader.velocityWrites);
    assertEquals(120, leader.currentLimit);
    for (var follower : followers) {
      assertEquals(0, follower.beginCalls);
      assertEquals(120, follower.currentLimit);
    }
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(flywheel.prespinInhibited);
    assertFalse(flywheel.hasTuningRestoreFailure());
  }

  @Test
  void unverifiableFollowerLicenseStopsSetupEvenWhenLeaderIsReady() {
    followers[2].readinessFailure = "CAN 46: could not verify Phoenix Pro license";
    command.initialize();
    assertTrue(command.isFinished());
    assertTrue(command.getFailureReason().contains("could not verify"));
    assertEquals(0, leader.beginCalls);
    assertEquals(0, leader.gainWrites);
    assertEquals(0, leader.velocityWrites);
    for (var follower : followers) assertEquals(0, follower.beginCalls);
    finishRun();
    assertFalse(command.wasSuccessful());
  }

  @Test
  void interruptionRestoresEveryMotorAndLeavesPrespinInhibited() {
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.FEEDFORWARD_HIGH);
    assertNotEquals(leader.originalGains[0], leader.gains[0]);
    command.end(true);
    ended = true;
    assertFalse(command.wasSuccessful());
    assertArrayEquals(leader.originalGains, leader.gains);
    assertEquals(120, leader.currentLimit);
    for (var follower : followers) {
      assertArrayEquals(follower.originalGains, follower.gains);
      assertEquals(120, follower.currentLimit);
      assertTrue(follower.following);
    }
    assertEquals(0, leader.target);
    assertTrue(flywheel.prespinInhibited);
    assertFalse(leader.legacyGainWrite);
  }

  @Test
  void successfulCandidateIsValidatedAtEndpointsAndOriginalSettingsAreRestored() {
    command.initialize();
    finishRun();
    assertTrue(command.wasSuccessful(), command.getFailureReason());
    assertArrayEquals(leader.originalGains, leader.gains);
    assertTrue(leader.validationLowSeen);
    assertTrue(leader.validationHighSeen);
    assertEquals(0, leader.target);
  }

  @Test
  void validationFailureNeverReportsSuccessOrLeavesCandidateActive() {
    leader.measure =
        t ->
            command.getPhase() == FlywheelAutoTuneCommand.Phase.VALIDATE
                ? leader.target * 0.8
                : leader.target;
    command.initialize();
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(
        command.getFailureReason().contains("Validation failed"), command.getFailureReason());
    assertArrayEquals(leader.originalGains, leader.gains);
  }

  @Test
  void missingHighRateDataAbortsInsteadOfQualifyingZeros() {
    leader.noSamples = true;
    command.initialize();
    finishRun();
    assertTrue(command.getFailureReason().contains("velocity samples"));
    assertFalse(command.wasSuccessful());
  }

  @Test
  void invalidFollowerTelemetryAbortsTheWholeMechanism() {
    followers[2].connected = false;
    command.initialize();
    finishRun();
    assertTrue(command.getFailureReason().contains("Motor 3 telemetry"));
    assertEquals(0, leader.target);
  }

  @Test
  void partiallyFailedInitializationRestoresPreviouslyChangedLimits() {
    followers[1].failBegin = true;
    command.initialize();
    assertTrue(command.isFinished());
    finishRun();
    assertEquals(120, leader.currentLimit);
    assertEquals(120, followers[0].currentLimit);
    assertEquals(120, followers[1].currentLimit);
    assertFalse(command.wasSuccessful());
  }

  @Test
  void failedRestorationInvalidatesOtherwiseSuccessfulRun() {
    followers[0].failRestore = true;
    command.initialize();
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(flywheel.hasTuningRestoreFailure());
    assertTrue(command.getFailureReason().contains("restore"));
  }

  @Test
  void initializationWaitsForAnAlreadySpinningWheel() {
    leader.measure =
        t -> command.getPhase() == FlywheelAutoTuneCommand.Phase.WAIT_FOR_STOP ? 20 : leader.target;
    command.initialize();
    finishRun();
    assertTrue(command.getFailureReason().contains("did not stop"));
    assertEquals(0, leader.gainWrites);
  }

  @Test
  void followerOverspeedDuringStartupStillAbortsBeforeApplyingVoltage() {
    command =
        new FlywheelAutoTuneCommand(
            flywheel,
            fastConfig(FlywheelAutoTuneConfig.forFeederVoltage()),
            () -> now,
            FlywheelTuningMode.VOLTAGE);
    followers[0].measurementNoise = t -> -2035.4575152149118;
    command.initialize();
    finishRun();
    assertTrue(command.getFailureReason().contains("Motor 1 exceeded tuning speed limit"));
    assertTrue(command.getFailureReason().contains("WAIT_FOR_STOP"));
    assertTrue(command.getFailureReason().contains("limit 2200.0 RPM"));
    assertTrue(leader.voltageRequests.isEmpty());
    assertEquals(0, leader.gainWrites);
    assertFalse(command.wasSuccessful());
  }

  @Test
  void overSpeedAndLowBatteryAreCheckedDuringValidation() {
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.VALIDATE);
    leader.measure = t -> 1000;
    finishRun();
    assertTrue(command.getFailureReason().contains("speed limit"));
    assertFalse(command.wasSuccessful());
  }

  @Test
  void lowBatteryAbortsBeforeChangingGains() {
    leader.supplyVoltage = 8;
    command.initialize();
    finishRun();
    assertTrue(command.getFailureReason().contains("supply voltage"));
    assertEquals(0, leader.gainWrites);
  }

  @Test
  void rejectedGainWriteStopsAndRestores() {
    leader.failGainWrite = true;
    command.initialize();
    finishRun();
    assertTrue(command.getFailureReason().contains("rejected"));
    assertArrayEquals(leader.originalGains, leader.gains);
  }

  @Test
  void saturatedOperatingPointCannotBeUsedToEstimateFeedforward() {
    leader.current = 40;
    for (var follower : followers) follower.current = 40;
    command.initialize();
    finishRun();
    assertTrue(command.getFailureReason().contains("saturated"));
    assertFalse(command.wasSuccessful());
  }

  @Test
  void persistentWrongSpeedExhaustsTheSearchInsteadOfClaimingConvergence() {
    leader.measure = t -> leader.target * 0.5;
    command.initialize();
    finishRun();
    assertTrue(command.getFailureReason().contains("adjustment limit"), command.getFailureReason());
    assertFalse(command.wasSuccessful());
  }

  @Test
  void sampleRateTooLowTimesOutWithoutBeingCalledStable() {
    leader.sampleCount = 1;
    command.initialize();
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(command.getFailureReason().contains("high-rate measurements"));
  }

  @Test
  void smoothedVelocityFallsBackToMeasuredVelocityOutsideTuning() {
    leader.target = 123;
    leader.readInputs(flywheel.motorInputs());
    assertEquals(123, flywheel.getSmoothedVelocity());
  }

  @Test
  void overshootRejectsTheCandidateInsteadOfApplyingAnUntestedBackoff() {
    leader.measure =
        t ->
            command.getPhase() == FlywheelAutoTuneCommand.Phase.KP_UP
                ? leader.target * 1.07
                : leader.target;
    command.initialize();
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(command.getFailureReason().contains("overshoot"), command.getFailureReason());
    assertArrayEquals(leader.originalGains, leader.gains);
  }

  @Test
  void slowStepCannotPassByExhaustingTheGainSearch() {
    var c = fastConfig();
    var r = c.response();
    var bounded =
        new FlywheelAutoTuneConfig(
            c.minVelocity(),
            c.maxVelocity(),
            c.maxCurrentAmps(),
            c.maxSafeVelocity(),
            c.minSupplyVoltage(),
            c.absoluteError(),
            c.feedforwardErrorFraction(),
            c.validationErrorFraction(),
            c.globalTimeoutSeconds(),
            c.maxAdjustments(),
            c.maxFeedforwardPasses(),
            c.validationVelocities(),
            c.settling(),
            c.voltageCharacterizationSettling(),
            new FlywheelAutoTuneConfig.Response(
                r.initialKP(),
                r.initialKP(),
                r.multiplier(),
                r.maxResponseSeconds(),
                r.maxOvershootFraction()));
    command = new FlywheelAutoTuneCommand(flywheel, bounded, () -> now);
    leader.measure =
        t ->
            command.getPhase() == FlywheelAutoTuneCommand.Phase.KP_UP
                ? leader.target * 0.98
                : leader.target;
    command.initialize();
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(command.getFailureReason().contains("search bounds"), command.getFailureReason());
  }

  @Test
  void currentMismatchDetectsANoncontributingFollower() {
    leader.current = 8;
    for (var follower : followers) follower.current = 8;
    followers[2].current = 0;
    command.initialize();
    finishRun();
    assertFalse(command.wasSuccessful());
    assertTrue(command.getFailureReason().contains("Follower 3"), command.getFailureReason());
  }

  @Test
  void delayedSchedulerCannotAcceptAValidationPointAfterItsDeadline() {
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.VALIDATE);
    for (int i = 0; i < 6; i++) tick();
    tickAfterGap(1.0);
    assertTrue(command.isFinished());
    assertTrue(command.getFailureReason().contains("did not settle"));
    finishRun();
    assertFalse(command.wasSuccessful());
  }

  @Test
  void delayedSchedulerCannotPassAStepAfterItsResponseDeadline() {
    command.initialize();
    runToPhase(FlywheelAutoTuneCommand.Phase.KP_UP);
    for (int i = 0; i < 6; i++) tick();
    double previousKP = leader.gains[0];
    tickAfterGap(0.5);
    assertEquals(FlywheelAutoTuneCommand.Phase.KP_PREPARE, command.getPhase());
    assertTrue(leader.gains[0] > previousKP);
  }

  private void tickAfterGap(double seconds) {
    // The sampler keeps collecting while the command scheduler is delayed.
    now += seconds;
    leader.sampleDurationSeconds = seconds;
    leader.sampleCount = (int) (seconds * 1000);
    flywheel.periodic();
    command.execute();
    leader.sampleDurationSeconds = 0.02;
    leader.sampleCount = 20;
  }

  private class TestFlywheel extends FlywheelSubsystem<FakeIO> {
    boolean prespinInhibited;

    TestFlywheel(FlywheelSubsystemConfig config) {
      super(config, leader, followers);
    }

    @Override
    protected void onTuningStarted() {
      prespinInhibited = true;
    }

    MotorInputs motorInputs() {
      return inputs;
    }

    FlywheelSubsystemConfig flywheelConfigForTest() {
      return flywheelConfig;
    }
  }

  private record VelocityRequest(FlywheelAutoTuneCommand.Phase phase, double kP, double target) {}

  private class FakeIO extends DisabledFlywheelIO {
    final FakeIO leaderIO;
    final double[] originalGains = {5, 0.5, 0.1, 0.2, 3, 0.3, 0.4};
    double[] gains = originalGains.clone(), lastCandidate;
    double target, currentLimit = 120, current = 1, supplyVoltage = 12;
    double voltageLimit = 8, requestedVoltageLimit;
    double sampleDurationSeconds = 0.02;
    boolean active, collectSamples, following, noSamples, connected = true;
    boolean proLicensed = true, proLicenseVerified = true, unlicensedFeatureInUse;
    boolean failBegin, failRestore, failGainWrite, legacyGainWrite, failStop, failFollow;
    boolean validationLowSeen, validationHighSeen;
    int gainWrites, beginCalls, velocityWrites, sampleCount = 20;
    String readinessFailure = "";
    FlywheelTuningMode mode;
    boolean commanded, openLoop, failVoltageWrite;
    double requestedVolts, appliedVoltageBias = -0.05, voltageOffset;
    final java.util.List<Double> voltageRequests = new java.util.ArrayList<>();
    final java.util.List<Double> validationTargets = new java.util.ArrayList<>();
    final java.util.List<VelocityRequest> velocityRequests = new java.util.ArrayList<>();
    DoubleUnaryOperator measure = t -> target;
    DoubleUnaryOperator measurementNoise = t -> 0;

    FakeIO(FakeIO leaderIO) {
      this.leaderIO = leaderIO;
    }

    double measured(double time) {
      return (leaderIO == null
              ? measure.applyAsDouble(time)
              : -leaderIO.measure.applyAsDouble(time))
          + measurementNoise.applyAsDouble(time);
    }

    @Override
    public void readInputs(MotorInputs inputs) {
      inputs.setVelocity(measured(now));
    }

    @Override
    public String checkTuningReadiness(FlywheelTuningMode mode) {
      return mode.enableFOC ? readinessFailure : "";
    }

    @Override
    public boolean beginTuning(
        FlywheelTuningMode mode, double limit, double voltageLimit, boolean collect) {
      this.mode = mode;
      requestedVoltageLimit = voltageLimit;
      beginCalls++;
      active = true;
      collectSamples = collect;
      if (mode == FlywheelTuningMode.TORQUE_CURRENT) currentLimit = limit;
      return !failBegin;
    }

    @Override
    public void readTuningInputs(FlywheelTuningInputs inputs) {
      inputs.connected = connected;
      inputs.proLicenseVerified = proLicenseVerified;
      inputs.proLicensed = proLicensed;
      inputs.unlicensedFeatureInUse = unlicensedFeatureInUse;
      inputs.proLicenseAgeSeconds = 0;
      inputs.unlicensedFaultAgeSeconds = 0;
      inputs.signalAgeSeconds = 0;
      inputs.velocity = measured(now);
      inputs.torqueCurrentAmps = mode != null && mode.isVoltage() ? 0 : current;
      inputs.statorCurrentAmps = current;
      inputs.statorLimitAmps = currentLimit;
      inputs.voltageLimitVolts = voltageLimit;
      inputs.forwardVoltageLimitVolts = voltageLimit;
      inputs.reverseVoltageLimitVolts = voltageLimit;
      inputs.torqueLimitAmps = currentLimit;
      inputs.supplyCurrentAmps = 1;
      inputs.supplyLimitAmps = 40;
      inputs.supplyVoltage = supplyVoltage;
      inputs.motorVoltage =
          mode != null && mode.isVoltage() ? measuredVoltage() + voltageOffset : 2;
      int count = collectSamples && !noSamples ? sampleCount : 0;
      inputs.timestamps = new double[count];
      inputs.velocities = new double[count];
      for (int i = 0; i < count; i++) {
        double time = now - sampleDurationSeconds + (i + 1) * sampleDurationSeconds / count;
        inputs.timestamps[i] = time;
        inputs.velocities[i] = measured(time);
      }
    }

    @Override
    public boolean applyTuningGains(double p, double s, double v) {
      gainWrites++;
      if (failGainWrite) return false;
      gains = new double[] {p, 0, 0, 0, s, 0, v};
      lastCandidate = gains.clone();
      return true;
    }

    double measuredVoltage() {
      if (leaderIO != null) return leaderIO.measuredVoltage();
      if (!commanded) return 0;
      if (openLoop) return requestedVolts + appliedVoltageBias;
      return gains[4]
          + gains[6] * target / (2 * Math.PI)
          + gains[0] * (target - measured(now)) / (2 * Math.PI);
    }

    @Override
    public boolean commandTuningVoltage(double volts) {
      if (failVoltageWrite) return false;
      voltageRequests.add(volts);
      requestedVolts = volts;
      openLoop = commanded = true;
      return true;
    }

    @Override
    public boolean commandTuningVelocity(double velocity) {
      commanded = true;
      openLoop = false;
      velocityWrites++;
      target = velocity;
      velocityRequests.add(new VelocityRequest(command.getPhase(), gains[0], velocity));
      if (command.getPhase() == FlywheelAutoTuneCommand.Phase.VALIDATE) {
        validationTargets.add(velocity);
        validationLowSeen |= velocity == fastConfig().minVelocity();
        validationHighSeen |= velocity == fastConfig().maxVelocity();
      }
      return true;
    }

    @Override
    public boolean stopTuningMotor() {
      target = 0;
      commanded = false;
      following = false;
      return !failStop;
    }

    @Override
    public boolean followForTuning(CANDeviceId id, boolean opposed) {
      following = !failFollow;
      return !failFollow;
    }

    @Override
    public boolean endTuning() {
      if (failRestore) return false;
      gains = originalGains.clone();
      currentLimit = 120;
      collectSamples = active = false;
      return true;
    }

    @Override
    public void updatePIDFFMM(
        double p,
        double i,
        double d,
        double g,
        double s,
        double a,
        double v,
        double velo,
        double accel,
        double jerk) {
      legacyGainWrite = true;
    }
  }
}
