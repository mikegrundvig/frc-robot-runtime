package com.michaelgrundvig.frc.runtime.lib.rev;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Rotations;

import com.michaelgrundvig.frc.runtime.RobotSim;
import com.michaelgrundvig.frc.runtime.lib.timing.RobotLoop;
import com.michaelgrundvig.frc.world.robot.Motor;
import com.revrobotics.spark.SparkExtended;
import com.revrobotics.spark.SparkSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * One of REV's simulated SPARKs on a test's bench, its motor and its absolute encoder turned by the
 * test, on a battery that holds 12 V.
 *
 * <p>REV's simulation runs the SPARK's own firmware, a millisecond at a time, as WPILib's simulated
 * clock is stepped ({@link RobotSim#stepClock}). So nothing here shows until the clock has moved
 * on: a setting, a request, or where the motor was turned to. As on a real SPARK, a frame is sent
 * only once something has asked for it, and takes about a tenth of a second to start ({@link
 * #startFrames}).
 *
 * <p>The firmware counts its motor's turns by watching them, and a motor that jumps more than about
 * two turns between two of its milliseconds has its count start again. So the motor is never
 * jumped: it is taken where it is to go a little at a time, the clock moving on as it does.
 */
public final class SimulatedSpark {
  /** The battery, in volts. */
  public static final double BATTERY_VOLTS = 12;

  private static final double SECONDS_PER_MINUTE = 60;

  /** Loops enough for a frame asked for to start coming, and for what was sent to be read back. */
  private static final int SETTLING_LOOPS = 10;

  /**
   * The farthest the motor is moved between two of the firmware's milliseconds, in turns: well
   * under two, as the firmware can take two of the clock's steps as one.
   */
  private static final double MOST_AT_ONCE = 0.5;

  static final double FIRMWARE_PERIOD_SECONDS = 0.001;

  private final SparkExtended spark;
  private final SparkSim sim;

  /** Where the motor was last put, in turns, when, and how fast it has turned since. */
  private double putAt;

  private double putAtSeconds;
  private double turnsPerSecond;

  /**
   * Takes over a SPARK's motor, still, and enables the SPARK.
   *
   * @param spark the SPARK, already opened
   * @param motor the motor it turns
   */
  public SimulatedSpark(SparkExtended spark, Motor motor) {
    this.spark = spark;
    sim = new SparkSim(spark, motor.model());
    sim.setBusVoltage(BATTERY_VOLTS);
    sim.enable();
    put(0, 0);
  }

  /**
   * Asks for every frame the drivers read, and runs the clock until they come.
   *
   * @return this SPARK
   */
  public SimulatedSpark startFrames() {
    spark.getEncoder().getPosition();
    spark.getEncoder().getVelocity();
    spark.getAbsoluteEncoder().getPosition();
    spark.getAbsoluteEncoder().getVelocity();
    spark.getClosedLoopController().getSetpoint();
    spark.getAppliedOutput();
    spark.getOutputCurrent();
    spark.getBusVoltage();
    spark.getFaults();
    spark.getWarnings();
    settle();
    return this;
  }

  /** Runs the clock until what was sent has been taken and shows in the SPARK's frames. */
  public static void settle() {
    for (int i = 0; i < SETTLING_LOOPS; i++) {
      RobotSim.stepClock();
    }
  }

  /**
   * Takes the motor somewhere and holds it still there, at its own turns since the test took it
   * over. The SPARK's count is these turns, moved on by whatever it was last told its count is.
   */
  public void motorIs(double turns) {
    takeTo(turns);
    put(turns, 0);
  }

  /** Turns the motor for the next robot loop, so that it ends the loop at these turns. */
  public void motorEndsTheLoopAt(double turns, double rpm) {
    double start = turns - rpm / SECONDS_PER_MINUTE * RobotLoop.PERIOD_SECONDS;
    takeTo(start);
    put(start, rpm);
  }

  /** Turns the motor at a steady speed, from where it is now until it is turned again. */
  public void motorTurnsAt(double rpm) {
    put(turnsNow(), rpm);
  }

  private void put(double turns, double rpm) {
    putAt = turns;
    putAtSeconds = Timer.getTimestamp();
    turnsPerSecond = rpm / SECONDS_PER_MINUTE;
    sim.iterate(RPM.of(rpm), Rotations.of(turns));
  }

  private double turnsNow() {
    return putAt + turnsPerSecond * (Timer.getTimestamp() - putAtSeconds);
  }

  /** Takes the motor to within one move of somewhere, a millisecond for each move. */
  private void takeTo(double turns) {
    double left = turns - turnsNow();
    while (Math.abs(left) > MOST_AT_ONCE) {
      put(turnsNow() + Math.copySign(MOST_AT_ONCE, left), 0);
      SimHooks.stepTiming(FIRMWARE_PERIOD_SECONDS);
      left = turns - turnsNow();
    }
  }

  /**
   * Turns the absolute encoder on the data port.
   *
   * @param raw what the encoder itself reads, from 0 to 1. The SPARK applies its direction and its
   *     offset.
   */
  public void encoderIs(double raw) {
    sim.getAbsoluteEncoderSim().setPosition(raw - Math.floor(raw));
  }

  /** The setpoint its loop holds, in the loop's own units. */
  public double setpoint() {
    return spark.getClosedLoopController().getSetpoint().get();
  }

  /** The voltage across the motor, as the SPARK reports it. */
  public double volts() {
    return spark.getAppliedOutput().get(0.0) * spark.getBusVoltage().get(0.0);
  }

  /** REV's own handle on the simulated SPARK, for its switches. */
  public SparkSim sim() {
    return sim;
  }
}
