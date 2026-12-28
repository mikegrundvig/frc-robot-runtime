package com.michaelgrundvig.frc.runtime.subsystems.mechanisms;

import com.michaelgrundvig.frc.world.robot.ControllerPins;
import com.michaelgrundvig.frc.world.robot.Joint;
import com.michaelgrundvig.frc.world.robot.MechanismControl;
import com.michaelgrundvig.frc.world.robot.RobotMath;
import java.util.List;

/**
 * Joints on REV's SPARKs, in a build without REVLib: REV hasn't released it for this WPILib yet.
 * Such a joint runs in the simulator, which models a SPARK itself, and stays still on a robot. The
 * build takes this class while {@code vendordeps/REVLib.json} isn't there, and the one in {@code
 * src/rev} while it is.
 */
public final class SparkJoints {
  private SparkJoints() {}

  /** Whether this build can run a SPARK on a robot: it can't. */
  public static boolean available() {
    return false;
  }

  /**
   * A joint's IO, on the SPARKs its block names.
   *
   * @throws UnsupportedOperationException always: ask {@link #available} first
   */
  public static JointIO io(RobotMath math, Joint joint, ControllerPins pins) {
    throw new UnsupportedOperationException(
        joint.label() + " is on SPARKs, and this version of the runtime was built without REVLib");
  }

  /** What's doubtful in a joint's settings: the plan's notes, with no REV helper to add its own. */
  static List<String> notes(RobotMath math, Joint joint, MechanismControl control) {
    return ControllerSettings.plan(math, joint, control).notes();
  }
}
