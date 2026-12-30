package com.michaelgrundvig.frc.runtime.lib.rev;

import com.michaelgrundvig.frc.runtime.hardware.RevCalls;
import com.revrobotics.REVLibError;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkExtended;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.config.SparkExtendedConfig;
import com.revrobotics.util.Signal;
import java.util.HashSet;
import java.util.Optional;
import java.util.Set;
import org.wpilib.simulation.SimHooks;

/**
 * {@link RevCalls} for a test on REV's simulated SPARKs: every call goes through to REVLib, and it
 * adds what the simulation has none of. It raises a SPARK's "has reset" warning, and keeps the last
 * thing a SPARK's loop was asked for, with its feedforward. It also starts each SPARK's firmware.
 */
public final class StandInRevCalls extends RevCalls {
  /** What a SPARK's loop was asked for. */
  public record Asked(
      double setpoint,
      SparkLowLevel.ControlType type,
      ClosedLoopSlot slot,
      double feedforwardVolts) {}

  private static final SparkBase.Warnings HAS_RESET =
      new SparkBase.Warnings(false, false, false, false, false, false, true, false);

  private final Set<SparkExtended> restarted = new HashSet<>();
  private Optional<Asked> lastAsked = Optional.empty();

  /**
   * Has a SPARK say it restarted the next time its warnings are read. Whoever reads it clears its
   * faults, and from then on the SPARK's own warnings are read again.
   */
  public void raiseHasReset(SparkExtended spark) {
    restarted.add(spark);
  }

  /** The last thing any loop was asked for through this. */
  public Asked lastAsked() {
    return lastAsked.orElseThrow();
  }

  /**
   * Gives the simulated SPARK's firmware its first millisecond once it has its settings. Until then
   * it forgets what it is told its motor's count is, where a real one has long been running.
   */
  @Override
  public REVLibError resetAndSave(SparkExtended spark, SparkExtendedConfig settings) {
    REVLibError answer = super.resetAndSave(spark, settings);
    SimHooks.stepTiming(SimulatedSpark.FIRMWARE_PERIOD_SECONDS);
    return answer;
  }

  @Override
  public Signal<SparkBase.Warnings> stickyWarnings(SparkExtended spark) {
    Signal<SparkBase.Warnings> own = super.stickyWarnings(spark);
    return restarted.remove(spark) ? Signal.of(HAS_RESET, own.getTimestamp()) : own;
  }

  @Override
  public void ask(
      SparkClosedLoopController loop,
      double setpoint,
      SparkLowLevel.ControlType type,
      ClosedLoopSlot slot,
      double feedforwardVolts) {
    lastAsked = Optional.of(new Asked(setpoint, type, slot, feedforwardVolts));
    super.ask(loop, setpoint, type, slot, feedforwardVolts);
  }
}
