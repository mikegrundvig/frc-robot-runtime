package com.michaelgrundvig.frc.runtime.subsystems.drive;

import static org.assertj.core.api.Assertions.assertThatThrownBy;

import com.michaelgrundvig.frc.runtime.ExampleRobot;
import com.michaelgrundvig.frc.runtime.TestWiring;
import com.michaelgrundvig.frc.world.robot.CanBus;
import com.michaelgrundvig.frc.world.robot.Drivetrain;
import com.michaelgrundvig.frc.world.robot.SwerveWiring;
import org.junit.jupiter.api.Test;

/** A build without REVLib refuses a swerve module on SPARKs, saying why. */
class SparkModulesTest {
  @Test
  void aModuleOnSparksIsRefusedSayingWhy() {
    Drivetrain drivetrain =
        TestWiring.talons(
            ExampleRobot.SIM.definition().drivetrain(), CanBus.canivore("test"), 1, 11);
    SwerveWiring wiring = drivetrain.wiring().orElseThrow();

    assertThatThrownBy(() ->
            SparkModules.module(
                wiring.modules().get(0),
                wiring,
                drivetrain.corners().get(0).module(),
                new ModuleStartup(1, Runnable::run)))
        .isInstanceOf(UnsupportedOperationException.class)
        .hasMessageContaining("without REVLib");
  }
}
