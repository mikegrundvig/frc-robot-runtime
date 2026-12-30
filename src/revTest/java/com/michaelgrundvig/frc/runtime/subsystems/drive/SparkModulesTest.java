package com.michaelgrundvig.frc.runtime.subsystems.drive;

import static org.assertj.core.api.Assertions.assertThat;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Rotations;

import com.michaelgrundvig.frc.runtime.ExampleRobot;
import com.michaelgrundvig.frc.runtime.TestWiring;
import com.michaelgrundvig.frc.world.robot.CanBus;
import com.michaelgrundvig.frc.world.robot.Drivetrain;
import com.michaelgrundvig.frc.world.robot.DrivetrainModuleBuilder;
import com.michaelgrundvig.frc.world.robot.MechanismWiring;
import com.michaelgrundvig.frc.world.robot.Motor;
import com.michaelgrundvig.frc.world.robot.SwerveWiring;
import com.michaelgrundvig.frc.world.robot.SwerveWiringModuleWiringBuilder;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import java.util.stream.IntStream;
import org.junit.jupiter.api.Test;

/** A build with REVLib opens a swerve module's SPARKs, the ones the robot's wiring names. */
class SparkModulesTest {
  /** A port no other test's SPARKs are on: REV allows one SPARK for each CAN ID in a program. */
  private static final CanBus PORT = CanBus.port(CanBus.Systemcore.CAN_S1);

  /** Each corner's drive SPARK is a Flex, at 1, 3, 5 and 7, and its steering a MAX, one up. */
  @Test
  void eachCornerIsOnTheSparksItsWiringNames() {
    Drivetrain.Module module =
        DrivetrainModuleBuilder.builder(
                ExampleRobot.SIM.definition().drivetrain().corners().get(0).module())
            .driveMotor(Motor.NEO_VORTEX)
            .steerMotor(Motor.NEO_550)
            .couplingRatio(0)
            .build();
    Drivetrain maxSwerve =
        TestWiring.wired(
            Drivetrain.uniform(module, Inches.of(10), Inches.of(10)),
            SwerveWiring.PIGEON_2.can(PORT, 9),
            IntStream.of(1, 3, 5, 7).mapToObj(SparkModulesTest::sparks).toList());
    SwerveWiring wiring = maxSwerve.wiring().orElseThrow();

    for (int corner = 0; corner < 4; corner++) {
      ModuleIOSpark io =
          (ModuleIOSpark)
              SparkModules.module(
                  wiring.modules().get(corner),
                  wiring,
                  module,
                  new ModuleStartup(1, Runnable::run));

      int drive = 1 + 2 * corner;
      assertThat(io.drive()).isInstanceOf(SparkFlex.class);
      assertThat(io.drive().getDeviceId()).isEqualTo(drive);
      assertThat(io.steer()).isInstanceOf(SparkMax.class);
      assertThat(io.steer().getDeviceId()).isEqualTo(drive + 1);
    }
  }

  private static SwerveWiring.ModuleWiring sparks(int drive) {
    return SwerveWiringModuleWiringBuilder.builder()
        .drive(MechanismWiring.Controller.SPARK_FLEX.can(PORT, drive))
        .steering(MechanismWiring.Controller.SPARK_MAX.can(PORT, drive + 1))
        .encoder(MechanismWiring.DATA_PORT.offset(Rotations.of(0)))
        .build();
  }
}
