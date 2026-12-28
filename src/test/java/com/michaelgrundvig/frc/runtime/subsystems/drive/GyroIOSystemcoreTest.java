package com.michaelgrundvig.frc.runtime.subsystems.drive;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.within;

import com.michaelgrundvig.frc.runtime.RobotSim;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.simulation.OnboardIMUSim;
import org.wpilib.simulation.SimHooks;

/**
 * Systemcore's onboard IMU, off a robot: WPILib's simulation doesn't model it (it reads zero), so
 * this checks only that the IO reads it as the drivetrain expects, one reading a loop.
 */
@ExtendWith(RobotSim.class)
class GyroIOSystemcoreTest {
  @Test
  void itReportsOneReadingALoopAndCountsAsConnected() {
    RobotSim.setEnabled(false);
    GyroIOSystemcore flat = new GyroIOSystemcore(Rotation3d.ZERO);
    GyroIOInputsAutoLogged inputs = new GyroIOInputsAutoLogged();

    flat.updateInputs(inputs);
    SimHooks.stepTiming(0.02);
    flat.updateInputs(inputs);

    assertThat(inputs.connected).isTrue();
    assertThat(inputs.odometryTimestampsNanos).hasSize(1);
    assertThat(inputs.odometryYawsRad).containsExactly(inputs.yaw.getRadians());
    assertThat(inputs.yawVelocityRadPerSec).isFinite();
  }

  /**
   * Held still at a tilt, all the board feels is the table holding it up, so its accelerometer and
   * its angles must agree on which way is up. The readings are a production unit's, each an average
   * of half a second, tilted by hand about each axis in turn.
   */
  @ParameterizedTest(name = "roll {0}°, pitch {1}°")
  @CsvSource({"21.6, -1.2, 3.64, -0.16, 9.12", "-1.0, 14.8, -0.18, 2.52, 9.57"})
  void heldTiltedItsAccelerometerAgreesWithItsAngles(
      double rollDegrees, double pitchDegrees, double accelX, double accelY, double accelZ) {
    double roll = Math.toRadians(rollDegrees);
    double pitch = Math.toRadians(pitchDegrees);

    Translation3d felt = GyroIOSystemcore.alongTheBoard(accelX, accelY, accelZ);

    Translation3d up =
        new Translation3d(
            -Math.sin(pitch), Math.sin(roll) * Math.cos(pitch), Math.cos(roll) * Math.cos(pitch));
    assertThat(felt.getDistance(up.times(9.81))).isLessThan(0.15);
  }

  /**
   * The robot speeds up forward at 1 m/s², the board turned a quarter turn left on it: the board is
   * pushed toward its right, which its accelerometer reads on its -x axis.
   */
  @Test
  void aTurnedBoardsAccelerationIsAlongTheRobotsAxes() {
    OnboardIMUSim.setAccelX(-1);
    GyroIOSystemcore turned = new GyroIOSystemcore(new Rotation3d(0, 0, Math.PI / 2));
    GyroIOInputsAutoLogged inputs = new GyroIOInputsAutoLogged();

    turned.updateInputs(inputs);
    OnboardIMUSim.setAccelX(0);

    assertThat(inputs.accelerationXMetersPerSecSq).as("forward").isCloseTo(1, within(1e-9));
    assertThat(inputs.accelerationYMetersPerSecSq).as("left").isCloseTo(0, within(1e-9));
  }

  /**
   * Nose up 15° on a bump, the board turned a quarter turn left on the robot: the board feels the
   * tilt about its own x axis, a roll, which is the robot's pitch. Read as it is, the robot would
   * seem rolled 15° and level fore and aft, and gravity's share would land on the wrong axis: 2.5
   * m/s² read as the robot sliding sideways, the gyro lost and the backup turning odometry.
   */
  @Test
  void aTurnedBoardsTiltIsTheRobotsAboutItsOwnAxes() {
    OnboardIMUSim.setAngleX(Math.toRadians(-15));
    OnboardIMUSim.setAngleY(0);
    GyroIOSystemcore turned = new GyroIOSystemcore(new Rotation3d(0, 0, Math.PI / 2));
    GyroIOInputsAutoLogged inputs = new GyroIOInputsAutoLogged();

    turned.updateInputs(inputs);
    OnboardIMUSim.setAngleX(0);

    assertThat(Math.toDegrees(inputs.pitchRad)).as("nose up").isCloseTo(-15, within(1e-9));
    assertThat(Math.toDegrees(inputs.rollRad)).isCloseTo(0, within(1e-9));
  }

  /**
   * How it's mounted follows from how the board is turned on the robot: flat, face up or face down;
   * stood on its long side, landscape; stood on its short side, portrait.
   */
  @Test
  void itsMountFollowsFromHowTheBoardIsTurned() {
    assertThat(GyroIOSystemcore.mount(Rotation3d.ZERO)).isEqualTo(OnboardIMU.MountOrientation.FLAT);
    assertThat(GyroIOSystemcore.mount(new Rotation3d(Math.PI, 0, Math.PI / 2)))
        .as("upside down, turned")
        .isEqualTo(OnboardIMU.MountOrientation.FLAT);
    assertThat(GyroIOSystemcore.mount(new Rotation3d(Math.PI / 2, 0, 0)))
        .as("rolled onto its long side")
        .isEqualTo(OnboardIMU.MountOrientation.LANDSCAPE);
    assertThat(GyroIOSystemcore.mount(new Rotation3d(0, Math.PI / 2, 0)))
        .as("pitched onto its short side")
        .isEqualTo(OnboardIMU.MountOrientation.PORTRAIT);
  }
}
