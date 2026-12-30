package com.michaelgrundvig.frc.runtime.hardware;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkExtended;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.config.SparkExtendedConfig;
import com.revrobotics.util.Signal;
import java.util.Queue;
import java.util.concurrent.ConcurrentLinkedQueue;

/**
 * The few calls to REVLib that REV's simulated SPARK can't show a test the whole of: it takes every
 * setting it is sent, never says it restarted, and doesn't show the feedforward it was asked for.
 * The IO layers make those calls through one of these, and the tests stand in for it.
 */
public class RevCalls {
  /**
   * Every SPARK opened, for as long as the program runs. REVLib frees one that nothing holds any
   * more from the garbage collector's own thread, with no lock against a thread that is in REVLib
   * at the time, and that can crash the program (as of 2027.0.0-beta-1). A robot holds its SPARKs
   * anyway; tests open many and drop them.
   */
  private static final Queue<SparkExtended> OPENED = new ConcurrentLinkedQueue<>();

  /** Keeps a SPARK that was just opened, for as long as the program runs, and hands it back. */
  public static SparkExtended kept(SparkExtended spark) {
    OPENED.add(spark);
    return spark;
  }

  /**
   * Whether a SPARK runs on the settings it was sent, going by its answer. One that is enabled
   * takes them and refuses to save them. That is how a robot program that restarts in a match finds
   * its SPARKs, and what they have saved is what it saved on them the last time it started.
   */
  public static boolean took(REVLibError answer) {
    return answer == REVLibError.kOk || answer == REVLibError.kCannotPersistParametersWhileEnabled;
  }

  /**
   * Sends a SPARK its whole configuration at startup and waits for its answer: reset to REV's
   * defaults, so nothing left on it from other code survives, the settings applied, and the result
   * saved on it, so a brownout falls back to these settings.
   */
  public REVLibError resetAndSave(SparkExtended spark, SparkExtendedConfig settings) {
    return spark.configure(
        settings, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  /** The warnings a SPARK keeps until its faults are cleared, "has reset" among them. */
  public Signal<SparkBase.Warnings> stickyWarnings(SparkExtended spark) {
    return spark.getStickyWarnings();
  }

  /**
   * Asks a SPARK's loop for a setpoint.
   *
   * @param loop the SPARK's loop
   * @param setpoint in the loop's own units
   * @param type what the setpoint is of
   * @param slot the gains to run on
   * @param feedforwardVolts added to the loop's output
   */
  public void ask(
      SparkClosedLoopController loop,
      double setpoint,
      SparkLowLevel.ControlType type,
      ClosedLoopSlot slot,
      double feedforwardVolts) {
    loop.setSetpoint(
        setpoint, type, slot, feedforwardVolts, SparkClosedLoopController.ArbFFUnits.kVoltage);
  }
}
