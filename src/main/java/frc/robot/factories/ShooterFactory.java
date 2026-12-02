package frc.robot.factories;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.shooter.TurretManager;
import frc.robot.subsystems.superstructure.Superstructure;
import frc.robot.subsystems.superstructure.Superstructure.Goal;

/**
 * Factory for creating shooter-related commands following Team 254's pattern. Static factory
 * methods for coordinating shooting operations between superstructure and turret.
 */
public final class ShooterFactory {

    private ShooterFactory() {}

    /**
     * Command to set the superstructure to SHOOTING state. Runs continuously - use with whileTrue()
     * bindings. Returns to IDLE when interrupted.
     *
     * @param superstructure The superstructure subsystem
     * @return Command that maintains SHOOTING state while running
     */
    public static Command setShootingCommand(Superstructure superstructure) {
        return superstructure
                .startEnd(
                        () -> superstructure.setGoal(Goal.SHOOTING),
                        () -> superstructure.setGoal(Goal.DEPLOYED_IDLE))
                .withName("setShootingCommand");
    }

    /**
     * Command to shoot while turrets track the hub. Returns to IDLE when interrupted.
     *
     * @param superstructure The superstructure subsystem
     * @param turretManager The turret manager subsystem
     * @return Command that shoots while tracking the hub
     */
    public static Command shootWithTrackingCommand(
            Superstructure superstructure, TurretManager turretManager) {
        return superstructure
                .startEnd(
                        () -> superstructure.setGoal(Goal.SHOOTING),
                        () -> superstructure.setGoal(Goal.DEPLOYED_IDLE))
                .withName("shootWithTrackingCommand");
    }

    /**
     * Command to ferry shoot toward the alliance corner. Switches turret target to the alliance
     * corner, enters SHOOTING state, and restores hub tracking when interrupted.
     *
     * @param superstructure The superstructure subsystem
     * @param turretManager The turret manager subsystem
     * @return Command that ferry shoots while tracking the alliance corner
     */
    public static Command ferryShotCommand(
            Superstructure superstructure, TurretManager turretManager) {
        return Commands.sequence(
                        Commands.runOnce(turretManager::trackAllianceCorner),
                        superstructure.run(() -> superstructure.setGoal(Goal.SHOOTING)))
                .finallyDo(
                        () -> {
                            superstructure.setGoal(Goal.DEPLOYED_IDLE);
                            turretManager.trackHub();
                        })
                .withName("ferryShotCommand");
    }

    /**
     * Full-field ferry shot. While held:
     *
     * <ul>
     *   <li>Both turrets aim at the nearest alliance corner.
     *   <li>Both hoods are forced to their maximum angle (full-field ferry override).
     *   <li>Both flywheels spin at the configured full-field ferry RPM (~3600).
     *   <li>The superstructure enters SHOOTING, so the spindexer feeds balls once the standard
     *       readiness gate (or dumb mode) is satisfied.
     * </ul>
     *
     * <p>On release, the ferry override is cleared, the superstructure returns to IDLE, and the
     * turrets resume tracking the hub. This composes cleanly with the existing shooting pipeline
     * and operator overrides: forceLowestHood and idle-duck still take precedence over the ferry
     * override, and dumb mode still bypasses tolerance gating as usual.
     *
     * @param superstructure The superstructure subsystem
     * @param turretManager The turret manager subsystem
     * @return Command that runs the full-field ferry while held
     */
    public static Command fullFieldFerryShotCommand(
            Superstructure superstructure, TurretManager turretManager) {
        return Commands.sequence(
                        Commands.runOnce(
                                () -> {
                                    turretManager.trackAllianceCorner();
                                    turretManager.setFullFieldFerryActive(true);
                                }),
                        superstructure.run(() -> superstructure.setGoal(Goal.SHOOTING)))
                .finallyDo(
                        () -> {
                            superstructure.setGoal(Goal.DEPLOYED_IDLE);
                            turretManager.setFullFieldFerryActive(false);
                            turretManager.trackHub();
                        })
                .withName("fullFieldFerryShotCommand");
    }

    /**
     * Command to force both hoods to their lowest angle, overriding all aiming. While held, hoods
     * are locked to minimum angle. On release, normal aiming resumes. Use with whileTrue() bindings
     * as an operator override.
     *
     * @param turretManager The turret manager subsystem
     * @return Command that forces lowest hood angle while running
     */
    public static Command forceLowestHoodCommand(TurretManager turretManager) {
        return Commands.startEnd(
                        () -> turretManager.setForceLowestHood(true),
                        () -> turretManager.setForceLowestHood(false))
                .withName("forceLowestHoodCommand");
    }

    /**
     * Command to wait for turrets to aim and then shoot. Waits until turrets are aligned before
     * starting to shoot. Use for autonomous sequences where precise aiming is required.
     *
     * @param superstructure The superstructure subsystem
     * @param turretManager The turret manager subsystem
     * @return Command that waits for aim then shoots
     */
    public static Command aimAndShootCommand(
            Superstructure superstructure, TurretManager turretManager) {
        return Commands.sequence(
                        Commands.waitUntil(turretManager::areBothAtTarget),
                        setShootingCommand(superstructure))
                .withName("aimThenShootCommand");
    }
}
