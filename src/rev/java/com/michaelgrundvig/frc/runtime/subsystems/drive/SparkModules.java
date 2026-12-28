package com.michaelgrundvig.frc.runtime.subsystems.drive;

import com.michaelgrundvig.frc.runtime.lib.wiring.CanPorts;
import com.michaelgrundvig.frc.world.robot.CanBus;
import com.michaelgrundvig.frc.world.robot.Drivetrain;
import com.michaelgrundvig.frc.world.robot.SwerveWiring;

/**
 * Swerve modules on REV's SPARKs, with REVLib. The build takes this class while {@code
 * vendordeps/REVLib.json} is there, and the one in {@code src/norev} while it isn't.
 */
final class SparkModules {
  private SparkModules() {}

  /** One module's hardware, on SPARKs. */
  static ModuleIO module(
      SwerveWiring.ModuleWiring module,
      SwerveWiring wiring,
      Drivetrain.Module hardware,
      ModuleStartup startup) {
    // SPARKs are on one of Systemcore's own CAN ports: a drivetrain of SPARKs on a CANivore is
    // refused by the robot's definition before this is built.
    CanBus.Port port = (CanBus.Port) wiring.canBus();
    return new ModuleIOSpark(
        module,
        CanPorts.of(port.port()),
        wiring.driveController(),
        wiring.steerController(),
        hardware,
        startup);
  }
}
