package com.michaelgrundvig.frc.runtime.subsystems.mechanisms;

import static com.michaelgrundvig.frc.world.robot.MechanismWiring.Controller.SPARK_MAX;
import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.assertThatThrownBy;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;

import com.michaelgrundvig.frc.runtime.ExampleRobot;
import com.michaelgrundvig.frc.world.robot.ControllerPins;
import com.michaelgrundvig.frc.world.robot.Gearing;
import com.michaelgrundvig.frc.world.robot.Joint;
import com.michaelgrundvig.frc.world.robot.MechanismControl;
import com.michaelgrundvig.frc.world.robot.Motor;
import com.michaelgrundvig.frc.world.robot.Part;
import com.michaelgrundvig.frc.world.robot.Range;
import com.michaelgrundvig.frc.world.robot.RevoluteJoint;
import org.junit.jupiter.api.Test;

/**
 * A build without REVLib says it can't run a SPARK, and refuses to by name if it's asked anyway.
 */
class WithoutRevLibTest {
  private static final RevoluteJoint ARM =
      Joint.pivot("arm", Part.CHASSIS, Joint.PITCH_UP)
          .at(Meters.of(-0.2), Meters.of(0), Meters.of(0.4))
          .range(Range.degrees(0, 90))
          .rest(Degrees.of(0))
          .motors(Motor.NEO.through(Gearing.of(50)).on(SPARK_MAX.can(12)))
          .control(MechanismControl.position(30).withKg(0));

  @Test
  void itSaysItCantRunASparkAndRefusesOneByName() {
    assertThat(SparkJoints.available()).isFalse();
    assertThatThrownBy(
            () -> SparkJoints.io(ExampleRobot.SIM.definition().math(), ARM, ControllerPins.NONE))
        .isInstanceOf(UnsupportedOperationException.class)
        .hasMessageContaining("arm")
        .hasMessageContaining("without REVLib");
  }
}
