package com.michaelgrundvig.frc.runtime.subsystems.mechanisms;

import static com.michaelgrundvig.frc.runtime.subsystems.mechanisms.JointFixtures.PIVOT;
import static com.michaelgrundvig.frc.runtime.subsystems.mechanisms.JointFixtures.gearing;
import static com.michaelgrundvig.frc.runtime.subsystems.mechanisms.JointFixtures.unmotored;
import static com.michaelgrundvig.frc.world.robot.MechanismWiring.Controller.SPARK_MAX;

import com.michaelgrundvig.frc.runtime.RobotSim;
import com.michaelgrundvig.frc.runtime.subsystems.mechanisms.UnconfiguredJointsTest.Row;
import com.michaelgrundvig.frc.world.robot.ControllerPins;
import com.michaelgrundvig.frc.world.robot.Joint;
import com.michaelgrundvig.frc.world.robot.Motor;
import com.michaelgrundvig.frc.world.robot.RobotDefinition;
import com.revrobotics.REVLibError;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.config.SparkBaseConfig;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;

/** A SPARK that never confirms its settings at startup, as {@link UnconfiguredJointsTest} asks. */
@ExtendWith(RobotSim.class)
class UnconfiguredSparksTest {
  @BeforeEach
  void enabled() {
    RobotSim.setEnabled(true);
  }

  /**
   * A pivot on two SPARK MAXes, leader first, at IDs no other test uses. REV allows one SPARK
   * object for each ID in a program, so each row has its own.
   */
  private static Joint sparks(int leader, int follower) {
    return unmotored(PIVOT)
        .motors(Motor.NEO.through(gearing(25)).on(SPARK_MAX.can(leader), SPARK_MAX.can(follower)));
  }

  private static final Joint SPARKS = sparks(50, 51);
  private static final Joint OTHER_SPARKS = sparks(48, 54);

  /** A SPARK joint whose SPARK at this CAN ID doesn't answer. */
  private static JointIO sparks(RobotDefinition robot, Joint joint, int notAnswering) {
    return new JointIOSpark(
        robot.math(),
        joint,
        ControllerPins.NONE,
        new JointIOSpark.Startup() {
          @Override
          REVLibError configure(SparkBase spark, SparkBaseConfig settings) {
            if (spark.getDeviceId() == notAnswering) {
              return REVLibError.kTimeout;
            }
            return super.configure(spark, settings);
          }
        });
  }

  @Test
  void aSparkThatNeverTakesItsSettingsIsNamedAndItsJointRefusesToMove() {
    UnconfiguredJointsTest.eachIsNamedAndItsJointRefusesToMove(
        List.of(
            new Row("SPARK leader", SPARKS, robot -> sparks(robot, SPARKS, 50), "motor 50"),
            new Row(
                "SPARK follower",
                OTHER_SPARKS,
                robot -> sparks(robot, OTHER_SPARKS, 54),
                "motor 54")));
  }
}
