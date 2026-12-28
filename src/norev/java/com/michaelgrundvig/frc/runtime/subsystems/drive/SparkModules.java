package com.michaelgrundvig.frc.runtime.subsystems.drive;

import com.michaelgrundvig.frc.world.robot.Drivetrain;
import com.michaelgrundvig.frc.world.robot.SwerveWiring;

/**
 * Swerve modules on REV's SPARKs, in a build without REVLib: REV hasn't released it for this WPILib
 * yet. A drivetrain of SPARKs runs in the simulator alone. The build takes this class while {@code
 * vendordeps/REVLib.json} isn't there, and the one in {@code src/rev} while it is.
 */
final class SparkModules {
  private SparkModules() {}

  /**
   * One module's hardware, on SPARKs.
   *
   * @throws UnsupportedOperationException always, saying why the drivetrain can't run on a robot
   */
  static ModuleIO module(
      SwerveWiring.ModuleWiring module,
      SwerveWiring wiring,
      Drivetrain.Module hardware,
      ModuleStartup startup) {
    throw new UnsupportedOperationException(
        "The drivetrain is on SPARKs, and this version of the runtime was built without REVLib, so"
            + " it runs in the simulator alone");
  }
}
