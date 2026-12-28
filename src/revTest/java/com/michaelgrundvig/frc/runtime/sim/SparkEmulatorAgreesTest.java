package com.michaelgrundvig.frc.runtime.sim;

import static com.michaelgrundvig.frc.runtime.subsystems.mechanisms.JointFixtures.PIVOT;
import static com.michaelgrundvig.frc.runtime.subsystems.mechanisms.JointFixtures.ROBOT;
import static com.michaelgrundvig.frc.runtime.subsystems.mechanisms.JointFixtures.gearing;
import static com.michaelgrundvig.frc.runtime.subsystems.mechanisms.JointFixtures.unmotored;
import static com.michaelgrundvig.frc.world.robot.MechanismWiring.Controller.SPARK_MAX;
import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.within;

import com.michaelgrundvig.frc.runtime.RobotSim;
import com.michaelgrundvig.frc.runtime.lib.wiring.CanPorts;
import com.michaelgrundvig.frc.runtime.subsystems.mechanisms.JointIO;
import com.michaelgrundvig.frc.runtime.subsystems.mechanisms.JointIOSpark;
import com.michaelgrundvig.frc.world.robot.CanBus;
import com.michaelgrundvig.frc.world.robot.ControllerPins;
import com.michaelgrundvig.frc.world.robot.MechanismWiring;
import com.michaelgrundvig.frc.world.robot.Motor;
import com.michaelgrundvig.frc.world.robot.RevoluteJoint;
import com.michaelgrundvig.frc.world.robot.RobotDefinition;
import com.michaelgrundvig.frc.world.robot.RobotMath;
import java.util.Locale;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.wpilib.simulation.SimDeviceSim;

/** The simulator's own SPARK against REV's simulated one. */
@ExtendWith(RobotSim.class)
class SparkEmulatorAgreesTest {
  /**
   * A joint wired to a SPARK is simulated as one, and asked what the robot's own SPARK is: held at
   * where it rests, the volts the simulator puts across its motor are the feedforward the robot
   * sends REV's simulated SPARK for the same request.
   */
  @Test
  void theSimulatorsSparkIsAskedWhatTheRobotsIs() {
    MechanismWiring.Device wired = SPARK_MAX.can(62);
    RevoluteJoint pivot =
        unmotored(PIVOT)
            .motors(Motor.NEO.through(gearing(25)).on(wired))
            .retuned(control -> control.withKs(0.2).withKd(1.5));
    RobotDefinition robot = ROBOT.with(pivot);
    JointIOSpark onRobot = new JointIOSpark(robot.math(), pivot, ControllerPins.NONE);
    JointIO simulated = new JointSimulation(robot).io(pivot);
    JointIO.JointIOInputs inputs = new JointIO.JointIOInputs();
    double rest = RobotMath.restPosition(PIVOT);

    onRobot.updateInputs(inputs);
    onRobot.setPosition(rest, 0.4, 0.25);
    simulated.updateInputs(inputs);
    simulated.setPosition(rest, 0.4, 0.25);
    ((JointIOSim) simulated).step(JointIOSim.DEVICE_LOOP_SECONDS, 0);
    simulated.updateInputs(inputs);

    SimDeviceSim spark =
        new SimDeviceSim(
            String.format(
                Locale.ROOT,
                "SPARK MAX [%d,%d]",
                CanPorts.of(((CanBus.Port) wired.bus()).port()).value,
                wired.id()));
    assertThat(simulated).isInstanceOf(JointIOSim.class);
    // A SPARK holds its feedforward as a float.
    assertThat(inputs.appliedVolts)
        .isCloseTo(spark.getDouble("Arbitrary Feedforward").get(), within(1e-6))
        .isPositive();
  }
}
