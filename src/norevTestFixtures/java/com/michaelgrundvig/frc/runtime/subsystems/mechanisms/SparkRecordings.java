package com.michaelgrundvig.frc.runtime.subsystems.mechanisms;

import com.michaelgrundvig.frc.world.robot.Joint;
import com.michaelgrundvig.frc.world.robot.RobotMath;
import java.util.List;

/**
 * A SPARK joint's settings, as a recording's rows ({@link JointRecordings#settings}), in a build
 * without REVLib: one row that says so, since REV's settings can't be made without it.
 */
final class SparkRecordings {
  private SparkRecordings() {}

  static void settings(List<String> rows, RobotMath math, Joint joint) {
    rows.add(String.join(",", joint.label(), "robot", "", "REVLib", "not in this build"));
  }
}
