package com.michaelgrundvig.frc.runtime.subsystems.mechanisms;

import com.michaelgrundvig.frc.runtime.lib.rev.RevMechanism;
import com.michaelgrundvig.frc.world.robot.ControllerPins;
import com.michaelgrundvig.frc.world.robot.ControllerPlan;
import com.michaelgrundvig.frc.world.robot.Driven;
import com.michaelgrundvig.frc.world.robot.Joint;
import com.michaelgrundvig.frc.world.robot.MechanismControl;
import com.michaelgrundvig.frc.world.robot.MechanismWiring;
import com.michaelgrundvig.frc.world.robot.RobotMath;
import java.util.List;
import java.util.Objects;
import java.util.Optional;

/**
 * Joints on REV's SPARKs, with REVLib. The rest of the runtime reaches REV's joints only through
 * this class. The build takes this one while {@code vendordeps/REVLib.json} is there, and the one
 * in {@code src/norev} while it isn't.
 */
public final class SparkJoints {
  private SparkJoints() {}

  /** Whether this build can run a SPARK on a robot: it can. */
  public static boolean available() {
    return true;
  }

  /** A joint's IO, on the SPARKs its block names. */
  public static JointIO io(RobotMath math, Joint joint, ControllerPins pins) {
    return new JointIOSpark(math, joint, pins);
  }

  /** What's doubtful in a joint's settings: the plan's notes, then the REV helper's. */
  static List<String> notes(RobotMath math, Joint joint, MechanismControl control) {
    return settings(math, joint, control).notes();
  }

  /**
   * A SPARK MAX's or SPARK Flex's settings for a joint, from its block and a control. An encoder on
   * its data port is the definition's absolute encoder on it.
   *
   * @throws IllegalArgumentException for what the plan or the REV helper refuses
   */
  static RevMechanism.Settings settings(RobotMath math, Joint joint, MechanismControl control) {
    ControllerPlan plan = ControllerSettings.plan(math, joint, control);
    Optional<MechanismWiring.DataPortEncoder> port =
        joint.driven().absoluteEncoder().flatMap(Driven.AbsoluteEncoder::dataPort);
    if (port.isEmpty()) {
      return RevMechanism.configure(plan);
    }
    return RevMechanism.configure(
        math, plan, Objects.requireNonNull(math.absoluteEncoder(joint)), port.get());
  }
}
