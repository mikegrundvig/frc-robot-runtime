package com.michaelgrundvig.frc.runtime.subsystems.mechanisms;

import static com.michaelgrundvig.frc.world.robot.MechanismWiring.DATA_PORT;
import static org.wpilib.units.Units.Rotations;

import com.michaelgrundvig.frc.runtime.RobotSim;
import com.michaelgrundvig.frc.runtime.lib.rev.RevMechanism;
import com.michaelgrundvig.frc.runtime.lib.rev.SimulatedSpark;
import com.michaelgrundvig.frc.runtime.lib.rev.StandInRevCalls;
import com.michaelgrundvig.frc.runtime.lib.timing.RobotLoop;
import com.michaelgrundvig.frc.world.robot.CanBus;
import com.michaelgrundvig.frc.world.robot.ControllerPins;
import com.michaelgrundvig.frc.world.robot.Driven;
import com.michaelgrundvig.frc.world.robot.Joint;
import com.michaelgrundvig.frc.world.robot.MechanismControl;
import com.michaelgrundvig.frc.world.robot.MechanismRotations;
import com.michaelgrundvig.frc.world.robot.MechanismWiring;
import com.michaelgrundvig.frc.world.robot.Motor;
import com.michaelgrundvig.frc.world.robot.RobotDefinition;
import com.michaelgrundvig.frc.world.robot.SensorWiring;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkExtended;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkExtendedConfig;
import com.revrobotics.util.Signal;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.OptionalDouble;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * The conformance suite's bench for the REV joint ({@link JointIOSpark}), against REV's own
 * simulated SPARK: a SPARK MAX turning a NEO, or a SPARK Flex turning a NEO Vortex.
 *
 * <p>REV's simulated SPARK runs the firmware a real one does, as the simulated clock is stepped
 * ({@link SimulatedSpark}): its own count of its motor's turns, its loops, its limits and its
 * followers are REV's. The bench turns the motor and the encoder on the data port, and nothing
 * else. The firmware works its motor's speed out from the turns it sees, so a joint put somewhere
 * moving ({@link Rig#jointMoves}) runs up to there first, and runs on through it.
 *
 * <p>It always answers and never restarts. A lost frame goes in through the driver's own door for
 * one ({@link JointIOSpark#updateInputs(JointIO.JointIOInputs, Signal, Signal)}). A restart is the
 * "has reset" warning, raised by the bench ({@link StandInRevCalls}), with what a restart does to a
 * SPARK done by the bench too: its motor's count back at zero, and its settings back as they were
 * saved at startup.
 *
 * <p>Every power-on is on SPARKs at CAN IDs that have not been used, on a port no other test's
 * SPARKs are on, so nothing is left on one from the power-on before.
 */
public final class SparkJointBench implements JointBench {
  private static final double MILLISECONDS_PER_SECOND = 1000;

  /** Loops enough for a SPARK's measure of its motor's speed to settle. */
  private static final int RUN_UP_LOOPS = 20;

  /** A SPARK reports its motor's speed in rotations a minute. */
  private static final double SECONDS_PER_MINUTE = 60;

  /** The first CAN ID not yet used on each kind's port, for the life of the JVM. */
  private static final AtomicInteger NEXT_MAX_ID = new AtomicInteger(1);

  private static final AtomicInteger NEXT_FLEX_ID = new AtomicInteger(1);

  private final MechanismWiring.Controller kind;

  /**
   * @param kind the controller on the bench: a SPARK MAX or a SPARK Flex
   */
  public SparkJointBench(MechanismWiring.Controller kind) {
    this.kind = kind;
  }

  private boolean isFlex() {
    return kind == MechanismWiring.Controller.SPARK_FLEX;
  }

  @Override
  public String name() {
    return kind.shown();
  }

  @Override
  public Motor motor() {
    return isFlex() ? Motor.NEO_VORTEX : Motor.NEO;
  }

  private AtomicInteger nextId() {
    return isFlex() ? NEXT_FLEX_ID : NEXT_MAX_ID;
  }

  /** The port the bench's SPARKs are on: one for each kind, and neither the tests' usual port. */
  private CanBus port() {
    return CanBus.port(isFlex() ? CanBus.Systemcore.CAN_S3 : CanBus.Systemcore.CAN_S2);
  }

  /** The next SPARKs not yet used: the ones the next power-on opens. */
  @Override
  public MechanismWiring.Device controller(int index) {
    return kind.can(port(), nextId().get() + index);
  }

  @Override
  public Optional<MechanismWiring.EncoderWiring> encoderBesideTheCount() {
    return Optional.of(DATA_PORT.offset(Rotations.of(0)));
  }

  @Override
  public Optional<MechanismWiring.EncoderWiring> encoderTheLoopRunsOn() {
    return Optional.of(DATA_PORT.offset(Rotations.of(0)).closesLoop());
  }

  @Override
  public Optional<ControllerPins.Limit> limitReadElsewhere() {
    return Optional.empty();
  }

  @Override
  public Rig powerOn(RobotDefinition robot, Joint joint, ControllerPins pins, double poweredOnAt) {
    // The joint was wired to the next unused SPARKs: the power-on after this one gets the next.
    nextId().addAndGet(joint.driven().motors().orElseThrow().controllers().size());
    return new SparkRig(robot, joint, pins, poweredOnAt, kind, motor());
  }

  @Override
  public Optional<String> lacks(Ability ability) {
    return switch (ability) {
      case SILENCE_A_FOLLOWER -> Optional.of("REV's simulated SPARK always sends its faults");
      case SHOW_THE_SUPPLY_LIMIT -> Optional.of("a SPARK has no limit on its supply current");
      case SHOW_CURRENT_EITHER_WAY ->
          Optional.of("REV's simulated SPARK shows no current while its output is backward");
      case RESTART_THE_LEADER,
          RESTART_A_FOLLOWER,
          LOSE_A_FRAME,
          SILENCE_THE_LEADER,
          SHOW_A_FOLLOWERS_OUTPUT,
          INTEGRATE_IN_TIME,
          TURN_THE_MOTOR_APART_FROM_ITS_LOOPS_ENCODER ->
          Optional.empty();
    };
  }

  @Override
  public Optional<String> knownDifference(JointClause clause) {
    return Optional.empty();
  }

  /** One REV joint, powered on. */
  private static final class SparkRig implements Rig {
    /** A frame that did not come, as REV hands one over: an error, with REV's default of zero. */
    private static final Signal<Double> LOST = Signal.ofError(0.0, REVLibError.kTimeout, 0);

    private final JointIOSpark spark;
    private final StandInRevCalls rev = new StandInRevCalls();

    /** Each simulated SPARK, the leader and then its followers, as {@code opened} has them. */
    private final List<SimulatedSpark> simulated = new ArrayList<>();

    private final List<SparkExtended> opened = new ArrayList<>();
    private final MechanismWiring.Controller kind;

    /** The leader's settings at startup, which a restart falls back to. */
    private final RevMechanism.Settings startup;

    private final MechanismControl startupControl;
    private final MechanismRotations rotations;

    /** How many turns the motor makes for one rotation of the mechanism. */
    private final double rotorRatio;

    /** The encoder on the leader's data port, if the joint has one. */
    private final Optional<MechanismWiring.DataPortEncoder> dataPort;

    /** Where the joint was when the motor's turns were zero. */
    private final double poweredOnAt;

    private double position;
    private double velocity;
    private double encoderSlip;
    private int steps;
    private boolean silent;
    private boolean losesTheNextFrame;
    private final JointIO driver = new Driver();

    SparkRig(
        RobotDefinition robot,
        Joint joint,
        ControllerPins pins,
        double poweredOnAt,
        MechanismWiring.Controller kind,
        Motor motor) {
      this.kind = kind;
      this.poweredOnAt = poweredOnAt;
      position = poweredOnAt;
      startupControl = ControllerSettings.control(joint);
      startup = SparkJoints.settings(robot.math(), joint, startupControl);
      rotations = startup.rotations();
      rotorRatio = startup.rotorRatio();
      dataPort = joint.driven().absoluteEncoder().flatMap(Driven.AbsoluteEncoder::dataPort);

      RobotSim.setEnabled(true);
      spark = new JointIOSpark(robot.math(), joint, pins, rev);
      opened.add(spark.leader());
      for (int i = 0; i < startup.followers().size(); i++) {
        opened.add(spark.follower(i));
      }
      for (SparkExtended each : opened) {
        simulated.add(new SimulatedSpark(each, motor));
      }
      turnTheSensors();
      simulated.forEach(SimulatedSpark::startFrames);
    }

    private SimulatedSpark leader() {
      return simulated.get(LEADER);
    }

    /** A distance the joint moves, in the motor's turns. */
    private double turns(double distance) {
      return rotations.toRotations(distance) * rotorRatio;
    }

    /** Puts each motor, and the encoder on the data port, where the joint is, still. */
    private void turnTheSensors() {
      simulated.forEach(each -> each.motorIs(turns(position - poweredOnAt)));
      turnTheEncoder();
    }

    private void turnTheEncoder() {
      dataPort.ifPresent(
          port -> leader().encoderIs(port.raw(rotations.toRotations(position + encoderSlip))));
    }

    @Override
    public JointIO io() {
      return driver;
    }

    /** The driver, with the bench's hand on its frames: a lost or silent frame goes in as lost. */
    private final class Driver implements JointIO {
      @Override
      public void updateInputs(JointIOInputs inputs) {
        if (silent || losesTheNextFrame) {
          losesTheNextFrame = false;
          spark.updateInputs(inputs, LOST, LOST);
          return;
        }
        spark.updateInputs(inputs);
      }

      @Override
      public void setPosition(double position, double velocity, double feedforwardVolts) {
        spark.setPosition(position, velocity, feedforwardVolts);
      }

      @Override
      public void setVelocity(double velocity) {
        spark.setVelocity(velocity);
      }

      @Override
      public void setVoltage(double volts) {
        spark.setVoltage(volts);
      }

      @Override
      public void setDutyCycle(double share) {
        spark.setDutyCycle(share);
      }

      @Override
      public void stop() {
        spark.stop();
      }

      @Override
      public void home(double volts) {
        spark.home(volts);
      }

      @Override
      public void resetPosition(double position) {
        spark.resetPosition(position);
      }

      @Override
      public void retune(MechanismControl control) {
        spark.retune(control);
      }
    }

    /** Runs the simulated SPARKs for a loop, the joint ending it where the suite has it. */
    @Override
    public void step() {
      position += velocity * RobotLoop.PERIOD_SECONDS;
      turnTheEncoder();
      double rpm = turns(velocity) * SECONDS_PER_MINUTE;
      simulated.forEach(each -> each.motorEndsTheLoopAt(turns(position - poweredOnAt), rpm));
      RobotSim.stepClock();
      steps++;
    }

    @Override
    public double deviceSeconds() {
      return steps * RobotLoop.PERIOD_SECONDS;
    }

    @Override
    public void jointIs(double position) {
      jointMoves(position, 0);
    }

    @Override
    public void jointMoves(double position, double velocity) {
      this.position = position - velocity * RUN_UP_LOOPS * RobotLoop.PERIOD_SECONDS;
      this.velocity = velocity;
      turnTheSensors();
    }

    @Override
    public void encoderSlips(double off) {
      encoderSlip = off;
      turnTheEncoder();
    }

    /** REV's simulated limit input is "pressed" after the SPARK's polarity: pressed is tripped. */
    @Override
    public void limit(SensorWiring.Direction direction, boolean tripped) {
      if (direction == SensorWiring.Direction.FORWARD) {
        leader().sim().getForwardLimitSwitchSim().setPressed(tripped);
      } else {
        leader().sim().getReverseLimitSwitchSim().setPressed(tripped);
      }
    }

    /**
     * Raises a SPARK's "has reset" warning, and does to it what a restart does: its settings are
     * the ones saved on it at startup again, and the leader's motor counts from zero.
     */
    @Override
    public void restart(int device) {
      SparkExtended restarted = opened.get(device);
      restarted.configure(
          savedTuning(), ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
      if (device == LEADER) {
        restarted.configure(
            startup.softLimitsEnabled(kind, true),
            ResetMode.kNoResetSafeParameters,
            PersistMode.kNoPersistParameters);
        restarted.getEncoder().setPosition(0);
      }
      rev.raiseHasReset(restarted);
    }

    /** The tuning a SPARK was saved with at startup: its block's gains and current limit. */
    private SparkExtendedConfig savedTuning() {
      return startup.tuning(kind, startupControl);
    }

    @Override
    public void loseAFrame() {
      losesTheNextFrame = true;
    }

    @Override
    public void silence(int device, boolean silent) {
      if (device != LEADER) {
        throw new UnsupportedOperationException("REV's simulated follower cannot be silenced");
      }
      this.silent = silent;
    }

    @Override
    public double motorVolts(int device) {
      return simulated.get(device).volts();
    }

    @Override
    public MechanismControl.NeutralMode neutralMode() {
      SparkBaseConfig.IdleMode mode =
          switch (spark.leader()) {
            case SparkFlex flex -> flex.configAccessor.getIdleMode();
            case SparkMax max -> max.configAccessor.getIdleMode();
            default -> throw new IllegalStateException("neither a SPARK MAX nor a SPARK Flex");
          };
      return mode == SparkBaseConfig.IdleMode.kBrake
          ? MechanismControl.NeutralMode.BRAKE
          : MechanismControl.NeutralMode.COAST;
    }

    @Override
    public OptionalDouble supplyLimitAmps() {
      return OptionalDouble.empty();
    }

    /**
     * A SPARK holds its kI as a share of the battery's voltage for each turn of its motor and each
     * millisecond. The plan's is in volts for each of the joint's units and each second.
     */
    @Override
    public double positionKi() {
      double sparks =
          switch (spark.leader()) {
            case SparkFlex flex -> flex.configAccessor.closedLoop.getI(ClosedLoopSlot.kSlot0);
            case SparkMax max -> max.configAccessor.closedLoop.getI(ClosedLoopSlot.kSlot0);
            default -> throw new IllegalStateException("neither a SPARK MAX nor a SPARK Flex");
          };
      double motorTurnsPerUnit = rotorRatio / rotations.fromRotations(1);
      return sparks * SimulatedSpark.BATTERY_VOLTS * motorTurnsPerUnit * MILLISECONDS_PER_SECOND;
    }

    /** A SPARK runs its speeds on slot 1, which the driver gives a kP alone. */
    @Override
    public OptionalDouble speedKi() {
      return OptionalDouble.of(
          switch (spark.leader()) {
            case SparkFlex flex -> flex.configAccessor.closedLoop.getI(ClosedLoopSlot.kSlot1);
            case SparkMax max -> max.configAccessor.closedLoop.getI(ClosedLoopSlot.kSlot1);
            default -> throw new IllegalStateException("neither a SPARK MAX nor a SPARK Flex");
          });
    }

    @Override
    public void close() {
      spark.stop();
      opened.forEach(SparkExtended::close);
    }
  }
}
