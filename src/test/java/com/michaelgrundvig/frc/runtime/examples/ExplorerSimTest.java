package com.michaelgrundvig.frc.runtime.examples;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.within;

import com.michaelgrundvig.frc.runtime.ExampleRobot;
import com.michaelgrundvig.frc.runtime.RobotConfig;
import com.michaelgrundvig.frc.runtime.RobotConfigBuilder;
import com.michaelgrundvig.frc.runtime.RobotSim;
import com.michaelgrundvig.frc.runtime.lib.timing.RobotLoop;
import com.michaelgrundvig.frc.runtime.sim.SensorSimulation;
import com.michaelgrundvig.frc.simulation.SensorErrors;
import com.michaelgrundvig.frc.world.robot.Part;
import com.michaelgrundvig.frc.world.robot.RobotDefinitionBuilder;
import com.michaelgrundvig.frc.world.robot.Sensor;
import com.michaelgrundvig.frc.world.robot.SensorWiring;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Random;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.RegisterExtension;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;

/**
 * The template's robot with a switch on its front bumper, exploring a walled room in the simulator:
 * the field's perimeter, which the test plays, solid, tripping the bumper as it meets a wall.
 */
class ExplorerSimTest {
  /** The bumper switch: a contact switch on the chassis, on Systemcore's port 0. */
  static final Sensor.Switch FRONT_BUMPER =
      Sensor.Switch.contact("front bumper", Part.CHASSIS).on(SensorWiring.port(0).normallyOpen());

  /** The template's robot with the bumper switch. */
  static final RobotConfig ROBOT =
      RobotConfigBuilder.builder(ExampleRobot.SIM)
          .definition(
              RobotDefinitionBuilder.builder(ExampleRobot.SIM.definition())
                  .sensors(List.of(FRONT_BUMPER))
                  .build())
          .build();

  /** Half the bumpers' length and width, and the room's size. */
  private static final double REACH =
      ExampleRobot.SIM.definition().body().bumperLength().baseUnitMagnitude() / 2;

  private static final double SIDE =
      ExampleRobot.SIM.definition().body().bumperWidth().baseUnitMagnitude() / 2;

  private static final double HALF_LENGTH = RobotSim.FIELD.length() / 2;
  private static final double HALF_WIDTH = RobotSim.FIELD.width() / 2;

  @RegisterExtension final RobotSim sim = new RobotSim();

  private SensorSimulation sensors;
  private Command explore;

  @BeforeEach
  void build() {
    sim.build(ROBOT, SensorErrors.NONE);
    sensors = Objects.requireNonNull(sim.world().sensors());
    explore = new Explorer(sim.drive(), sim.joints(), FRONT_BUMPER, new Random(1)).explore();
    RobotSim.setEnabled(true);
    sim.scheduler().schedule(explore);
  }

  /**
   * In 40 s it drives into a wall, turns, and drives on, at least three times across a 16.5 m room:
   * every run square to the walls, since each turn is to the room's next quarter, and the estimate
   * knows which way it faces at each wall.
   *
   * <p>How square a run is adds three things: the turn's arrival (within 2° of the estimate), the
   * estimate's own heading error, and whatever the robot yaws on the way, since the forward run is
   * open-loop and nothing holds its heading. Measured on 2026-11-10: a run started while the robot
   * still slid sideways from the turn (the turn holds its place, and a camera recovery had just
   * moved the estimate 10 cm) yawed 2.5° in its first 0.4 s, to 2.3° off square at the wall, with
   * the estimate 0.16° from the truth. So the bound on squareness is 3°, and the estimate is held
   * to 1° of the truth at every bump, where it was within 0.4° all run long at the walls.
   */
  @Test
  void itDrivesTurnsAtEachWallAndDrivesOn() {
    List<Double> headingsAtBumps = new ArrayList<>();
    List<Double> estimateOffAtBumps = new ArrayList<>();
    boolean wasTouching = false;
    for (int i = 0; i < RobotLoop.loops(40); i++) {
      // A bump is a wall it drives into; brushing one as it turns beside it isn't.
      boolean driving = sim.drive().getRobotRelativeVelocities().vx > 0.5;
      boolean touching = loopInTheRoom();
      if (touching && !wasTouching && driving) {
        Rotation2d truth = sim.world().truePose().getRotation();
        headingsAtBumps.add(truth.getDegrees());
        estimateOffAtBumps.add(sim.drive().getPose().getRotation().minus(truth).getDegrees());
      }
      wasTouching = touching;
    }

    assertThat(headingsAtBumps).as("it bumped, turned and drove on").hasSizeGreaterThanOrEqualTo(3);
    for (double heading : headingsAtBumps) {
      assertThat(Math.abs(Math.IEEEremainder(heading, 90))).isCloseTo(0, within(3.0));
    }
    for (double off : estimateOffAtBumps) {
      assertThat(off)
          .as("the estimate's heading at a wall, against the truth")
          .isCloseTo(0, within(1.0));
    }
    assertThat(sim.scheduler().isRunning(explore)).isTrue();
  }

  /**
   * With its bumper switch lost, it reaches the first wall and pushes against it; its move forward
   * times out at 15 s, and it stops, rather than pushing the wall forever.
   */
  @Test
  void aLostBumperStopsIt() {
    sensors.silence(FRONT_BUMPER, true);
    for (int i = 0; i < RobotLoop.loops(16); i++) {
      loopInTheRoom();
    }

    assertThat(sim.scheduler().isRunning(explore)).as("it stopped").isFalse();
    assertThat(sim.drive().getRobotRelativeVelocities().vx).isCloseTo(0, within(0.05));
  }

  /**
   * One robot loop in the room: a robot whose bumpers have crossed a wall is put back against it,
   * and the bumper switch is pressed wherever the front bumper, one rigid bar, meets a wall.
   * Whether it's pressed.
   */
  private boolean loopInTheRoom() {
    Pose2d robot = sim.world().truePose();
    double pastX = 0;
    double pastY = 0;
    for (double[] corner :
        new double[][] {{REACH, SIDE}, {REACH, -SIDE}, {-REACH, SIDE}, {-REACH, -SIDE}}) {
      Pose2d at = robot.transformBy(new Transform2d(corner[0], corner[1], Rotation2d.ZERO));
      pastX =
          Math.abs(pastX) > Math.abs(over(at.getX(), HALF_LENGTH))
              ? pastX
              : over(at.getX(), HALF_LENGTH);
      pastY =
          Math.abs(pastY) > Math.abs(over(at.getY(), HALF_WIDTH))
              ? pastY
              : over(at.getY(), HALF_WIDTH);
    }
    if (pastX != 0 || pastY != 0) {
      robot = new Pose2d(robot.getX() - pastX, robot.getY() - pastY, robot.getRotation());
      sim.world().drivetrain().place(robot);
    }
    boolean touching = false;
    for (double across : new double[] {SIDE, 0, -SIDE}) {
      Pose2d at = robot.transformBy(new Transform2d(REACH, across, Rotation2d.ZERO));
      touching |=
          Math.abs(at.getX()) >= HALF_LENGTH - 0.01 || Math.abs(at.getY()) >= HALF_WIDTH - 0.01;
    }
    sensors.trip(FRONT_BUMPER, touching);
    sim.loop();
    return touching;
  }

  /** How far a point is past a wall this far either side of the middle: 0 between them. */
  private static double over(double at, double wall) {
    double past = Math.max(0, Math.abs(at) - wall);
    return Math.copySign(past, at);
  }
}
