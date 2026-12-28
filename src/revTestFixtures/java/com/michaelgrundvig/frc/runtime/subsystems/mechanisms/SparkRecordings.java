package com.michaelgrundvig.frc.runtime.subsystems.mechanisms;

import com.michaelgrundvig.frc.world.robot.Joint;
import com.michaelgrundvig.frc.world.robot.RobotMath;
import java.util.Comparator;
import java.util.List;

/** A SPARK joint's settings, as a recording's rows ({@link JointRecordings#settings}). */
final class SparkRecordings {
  private SparkRecordings() {}

  /** Every parameter a joint's SPARKs are told, by REV's number, and what the robot works out. */
  static void settings(List<String> rows, RobotMath math, Joint joint) {
    String label = joint.label();
    var settings = SparkJoints.settings(math, joint, ControllerSettings.control(joint));
    parameters(rows, label, "leader", settings.leader().flatten());
    for (var follower : settings.followers()) {
      parameters(rows, label, "follower " + follower.id(), follower.config().flatten());
    }
    rows.add(robots(label, "rotorRatio", settings.rotorRatio()));
    rows.add(robots(label, "loopRatio", settings.loopRatio()));
    rows.add(robots(label, "loopZero", settings.loopZero()));
    rows.add(robots(label, "positionKp", settings.positionKp()));
    rows.add(robots(label, "velocityKp", settings.velocityKp()));
    rows.add(robots(label, "windowEdge", settings.windowEdge()));
    rows.add(String.join(",", label, "robot", "", "closedLoop", "" + settings.closedLoop()));
    rows.add(
        String.join(
            ",",
            label,
            "robot",
            "",
            "absolute",
            settings.absolute().map(encoder -> encoder.label()).orElse("none")));
    settings
        .softLimits()
        .ifPresentOrElse(
            limits -> {
              rows.add(robots(label, "softLimits.lower", limits[0]));
              rows.add(robots(label, "softLimits.upper", limits[1]));
            },
            () -> rows.add(String.join(",", label, "robot", "", "softLimits", "none")));
  }

  private static String robots(String label, String setting, double value) {
    return String.join(",", label, "robot", "", setting, JointRecordings.number(value));
  }

  /**
   * A SPARK's parameters, as REV flattens them (a parameter's number and its value's bits, in hex),
   * in the order of their numbers: what the SPARK is told, exactly.
   */
  private static void parameters(List<String> rows, String label, String device, String flat) {
    flat.lines()
        .filter(line -> !line.isBlank())
        .map(line -> line.split(",", 2))
        .sorted(Comparator.comparingInt(pair -> Integer.parseInt(pair[0])))
        .forEach(pair -> rows.add(String.join(",", label, device, "parameter", pair[0], pair[1])));
  }
}
