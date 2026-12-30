package com.michaelgrundvig.frc.runtime.subsystems.drive;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Rotations;

import com.michaelgrundvig.frc.runtime.ExampleRobot;
import com.michaelgrundvig.frc.runtime.RobotSim;
import com.michaelgrundvig.frc.runtime.lib.rev.SimulatedSpark;
import com.michaelgrundvig.frc.runtime.lib.rev.StandInRevCalls;
import com.michaelgrundvig.frc.runtime.lib.timing.RobotLoop;
import com.michaelgrundvig.frc.world.robot.CanBus;
import com.michaelgrundvig.frc.world.robot.Drivetrain;
import com.michaelgrundvig.frc.world.robot.DrivetrainControl;
import com.michaelgrundvig.frc.world.robot.DrivetrainModuleBuilder;
import com.michaelgrundvig.frc.world.robot.MechanismWiring;
import com.michaelgrundvig.frc.world.robot.Motor;
import com.michaelgrundvig.frc.world.robot.SwerveWiring;
import com.michaelgrundvig.frc.world.robot.SwerveWiringModuleWiringBuilder;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicInteger;
import org.wpilib.hardware.bus.CANPort;

/**
 * The module conformance suite's bench for the REV module ({@link ModuleIOSpark}), against REV's
 * own simulated SPARKs: a SPARK Flex driving through a NEO Vortex and a SPARK MAX steering a NEO
 * 550, its absolute encoder on the steering SPARK's data port. As on the joints' REV bench, every
 * power-on is on SPARKs at CAN IDs not yet used, closed again when the suite is done with them.
 */
public final class SparkModuleBench implements ModuleBench {
  private static final double SECONDS_PER_MINUTE = 60;

  /** Loops enough for a SPARK's measure of its motor's speed to settle. */
  private static final int RUN_UP_LOOPS = 20;

  /** The first CAN ID not yet used on the bench's port, for the life of the JVM. */
  private static final AtomicInteger NEXT_ID = new AtomicInteger(1);

  /** REV's MAXSwerve: a Vortex driving through the template's gearing, a NEO 550 steering. */
  private static final Drivetrain.Module MODULE =
      DrivetrainModuleBuilder.builder(
              ExampleRobot.SIM.definition().drivetrain().corners().get(0).module())
          .driveMotor(Motor.NEO_VORTEX)
          .steerMotor(Motor.NEO_550)
          .couplingRatio(0)
          .build();

  @Override
  public String name() {
    return "a SPARK module";
  }

  @Override
  public double wheelRadiusMeters() {
    return MODULE.wheelRadius().in(Meters);
  }

  @Override
  public Rig powerOn(DrivetrainControl.SwerveGains gains, DrivetrainControl.Limits limits) {
    return new SparkRig(gains, limits, NEXT_ID.getAndAdd(2));
  }

  @Override
  public Optional<String> lacks(Ability ability) {
    if (ability == Ability.SHOW_CURRENT_EITHER_WAY) {
      return Optional.of("REV's simulated SPARK shows no current while its output is backward");
    }
    return Optional.empty();
  }

  @Override
  public Optional<String> knownDifference(ModuleClause clause) {
    return Optional.empty();
  }

  /** One REV module, powered on. */
  private static final class SparkRig implements Rig {
    private final StandInRevCalls rev = new StandInRevCalls();
    private final ModuleIOSpark io;
    private final SimulatedSpark drive;
    private final SimulatedSpark steer;
    private final double driveGearing = MODULE.driveGearing().ratio();
    private double wheelRotations;
    private double wheelRotationsPerSecond;
    private double moduleRotations;

    SparkRig(DrivetrainControl.SwerveGains gains, DrivetrainControl.Limits limits, int firstId) {
      RobotSim.setEnabled(true);
      CanBus port = CanBus.port(CanBus.Systemcore.CAN_S4);
      SwerveWiring.ModuleWiring wiring =
          SwerveWiringModuleWiringBuilder.builder()
              .drive(MechanismWiring.Controller.SPARK_FLEX.can(port, firstId))
              .steering(MechanismWiring.Controller.SPARK_MAX.can(port, firstId + 1))
              .encoder(MechanismWiring.DATA_PORT.offset(Rotations.of(0)))
              .build();
      io =
          new ModuleIOSpark(
              wiring,
              CANPort.CAN_S4,
              MechanismWiring.Controller.SPARK_FLEX,
              MechanismWiring.Controller.SPARK_MAX,
              MODULE,
              new ModuleStartup(5, Runnable::run),
              rev);
      io.configure(gains, limits);
      drive = new SimulatedSpark(io.drive(), MODULE.driveMotor());
      steer = new SimulatedSpark(io.steer(), MODULE.steerMotor());
      drive.startFrames();
      steer.startFrames();
    }

    @Override
    public ModuleIO io() {
      return io;
    }

    /** Runs both simulated SPARKs for a loop, the wheel ending it where the suite has it. */
    @Override
    public void step() {
      wheelRotations += wheelRotationsPerSecond * RobotLoop.PERIOD_SECONDS;
      double rpm = wheelRotationsPerSecond * driveGearing * SECONDS_PER_MINUTE;
      drive.motorEndsTheLoopAt(wheelRotations * driveGearing, rpm);
      steer.encoderIs(moduleRotations);
      RobotSim.stepClock();
    }

    /** The SPARK measures speed from the turns it sees, so the wheel runs up to there and on. */
    @Override
    public void wheelIs(double radians, double radiansPerSecond) {
      wheelRotationsPerSecond = radiansPerSecond / (2 * Math.PI);
      double runUp = wheelRotationsPerSecond * RUN_UP_LOOPS * RobotLoop.PERIOD_SECONDS;
      wheelRotations = radians / (2 * Math.PI) - runUp;
    }

    @Override
    public void moduleIs(double radians) {
      moduleRotations = radians / (2 * Math.PI);
    }

    /**
     * Has the drive SPARK say it restarted, and count its motor from zero where the wheel is now.
     * The bench leaves its settings as they were, where a real restart loses the session's tuning.
     */
    @Override
    public void restartTheDrive() {
      io.drive().getEncoder().setPosition(0);
      rev.raiseHasReset(io.drive());
    }

    @Override
    public double driveVolts() {
      return drive.volts();
    }

    @Override
    public double steerVolts() {
      return steer.volts();
    }

    @Override
    public void close() {
      io.stop();
      io.drive().close();
      io.steer().close();
    }
  }
}
