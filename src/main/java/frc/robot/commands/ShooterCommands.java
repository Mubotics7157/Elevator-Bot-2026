package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.shooter.TurretManager;
import frc.robot.subsystems.shooter.flywheel.Flywheel;
import frc.robot.subsystems.shooter.hood.Hood;
import frc.robot.subsystems.shooter.hood.HoodConstants;
import frc.robot.subsystems.shooter.turret.Turret;
import frc.robot.subsystems.shooter.turret.TurretConstants;
import java.text.DecimalFormat;
import java.text.NumberFormat;
import java.util.LinkedList;
import java.util.List;

/**
 * Factory class for shooter characterization commands. Based on Team 6328's AdvantageKit template
 * pattern from DriveCommands. All characterization routines (hood, flywheel, turret) are
 * dual-sided, characterizing left and right simultaneously.
 */
public class ShooterCommands {

    // Characterization constants
    private static final double FF_START_DELAY = 2.0; // Seconds to wait before ramping
    private static final double HOOD_RAMP_RATE = 0.1; // Volts/sec
    private static final double FLYWHEEL_RAMP_RATE = 0.1; // Volts/sec
    private static final double TURRET_RAMP_RATE = 0.1; // Volts/sec
    private static final double HOOD_SWEEP_TIMEOUT_SEC = 10.0;
    private static final double TURRET_SWEEP_TIMEOUT_SEC = 10.0;

    private ShooterCommands() {}

    // ==================== HOOD CHARACTERIZATION ====================

    /**
     * Measures the velocity feedforward constants (kS and kV) for both hood motors. Characterizes
     * left and right hoods simultaneously.
     *
     * <p>Run this command in autonomous mode. The command will automatically stop when approaching
     * the soft limits. Results are printed to console.
     *
     * @param turretManager The turret manager containing both shooting units
     * @return Command that characterizes both hoods
     */
    public static Command hoodFeedforwardCharacterization(TurretManager turretManager) {
        // Sample storage for left hood
        List<Double> leftVelocitySamples = new LinkedList<>();
        List<Double> leftVoltageSamples = new LinkedList<>();

        // Sample storage for right hood
        List<Double> rightVelocitySamples = new LinkedList<>();
        List<Double> rightVoltageSamples = new LinkedList<>();

        Timer timer = new Timer();
        double marginRad = Math.toRadians(5.0);

        Hood leftHood = turretManager.getLeftUnit().getHood();
        Hood rightHood = turretManager.getRightUnit().getHood();

        return Commands.sequence(
                        // Reset data
                        Commands.runOnce(
                                () -> {
                                    leftVelocitySamples.clear();
                                    leftVoltageSamples.clear();
                                    rightVelocitySamples.clear();
                                    rightVoltageSamples.clear();
                                }),

                        // Move hoods to minimum position for consistent starting point
                        Commands.runOnce(
                                () -> {
                                    leftHood.setAngle(HoodConstants.MIN_ANGLE_RAD);
                                    rightHood.setAngle(HoodConstants.MIN_ANGLE_RAD);
                                }),

                        // Wait for hoods to settle
                        Commands.waitSeconds(FF_START_DELAY),

                        // Start timer
                        Commands.runOnce(timer::restart),

                        // Ramp positive voltage and collect data while sweeping toward max angle
                        Commands.run(
                                        () -> {
                                            double voltage = timer.get() * HOOD_RAMP_RATE;

                                            // Apply voltage to both hoods
                                            leftHood.runVoltage(voltage);
                                            rightHood.runVoltage(voltage);

                                            // Collect positive-equivalent samples
                                            leftVelocitySamples.add(
                                                    Math.abs(leftHood.getVelocityRadPerSec()));
                                            leftVoltageSamples.add(Math.abs(voltage));
                                            rightVelocitySamples.add(
                                                    Math.abs(rightHood.getVelocityRadPerSec()));
                                            rightVoltageSamples.add(Math.abs(voltage));
                                        },
                                        leftHood,
                                        rightHood)
                                .until(
                                        () -> {
                                            // Stop when both sides approach the upper soft limit,
                                            // or when timeout expires.
                                            boolean leftAtUpper =
                                                    leftHood.getAngleRad()
                                                            >= (HoodConstants.MAX_ANGLE_RAD
                                                                    - marginRad);
                                            boolean rightAtUpper =
                                                    rightHood.getAngleRad()
                                                            >= (HoodConstants.MAX_ANGLE_RAD
                                                                    - marginRad);
                                            return (leftAtUpper && rightAtUpper)
                                                    || timer.get() >= HOOD_SWEEP_TIMEOUT_SEC;
                                        }),
                        Commands.runOnce(
                                () -> {
                                    leftHood.stop();
                                    rightHood.stop();
                                }),
                        Commands.waitSeconds(0.25),

                        // Start timer
                        Commands.runOnce(timer::restart),

                        // Ramp negative voltage and collect data while sweeping back toward min
                        Commands.run(
                                        () -> {
                                            double voltage = -timer.get() * HOOD_RAMP_RATE;

                                            leftHood.runVoltage(voltage);
                                            rightHood.runVoltage(voltage);

                                            leftVelocitySamples.add(
                                                    Math.abs(leftHood.getVelocityRadPerSec()));
                                            leftVoltageSamples.add(Math.abs(voltage));
                                            rightVelocitySamples.add(
                                                    Math.abs(rightHood.getVelocityRadPerSec()));
                                            rightVoltageSamples.add(Math.abs(voltage));
                                        },
                                        leftHood,
                                        rightHood)
                                .until(
                                        () -> {
                                            // Stop when both sides approach the lower soft limit,
                                            // or when timeout expires.
                                            boolean leftAtLower =
                                                    leftHood.getAngleRad()
                                                            <= (HoodConstants.MIN_ANGLE_RAD
                                                                    + marginRad);
                                            boolean rightAtLower =
                                                    rightHood.getAngleRad()
                                                            <= (HoodConstants.MIN_ANGLE_RAD
                                                                    + marginRad);
                                            return (leftAtLower && rightAtLower)
                                                    || timer.get() >= HOOD_SWEEP_TIMEOUT_SEC;
                                        }))
                .finallyDo(
                        () -> {
                            // Stop motors
                            leftHood.stop();
                            rightHood.stop();

                            // Calculate and print results
                            printCharacterizationResults(
                                    "Left Hood", leftVelocitySamples, leftVoltageSamples);
                            printCharacterizationResults(
                                    "Right Hood", rightVelocitySamples, rightVoltageSamples);
                        });
    }

    // ==================== FLYWHEEL CHARACTERIZATION ====================

    /**
     * Measures the velocity feedforward constants (kS and kV) for both flywheel motors.
     * Characterizes left and right flywheels simultaneously.
     *
     * <p>Run this command in autonomous mode. Cancel when sufficient data collected. Results are
     * printed to console.
     *
     * @param turretManager The turret manager containing both shooting units
     * @return Command that characterizes both flywheels
     */
    public static Command flywheelFeedforwardCharacterization(TurretManager turretManager) {
        List<Double> leftVelocitySamples = new LinkedList<>();
        List<Double> leftVoltageSamples = new LinkedList<>();
        List<Double> rightVelocitySamples = new LinkedList<>();
        List<Double> rightVoltageSamples = new LinkedList<>();

        Timer timer = new Timer();

        Flywheel leftFlywheel = turretManager.getLeftUnit().getFlywheel();
        Flywheel rightFlywheel = turretManager.getRightUnit().getFlywheel();

        return Commands.sequence(
                        // Reset data
                        Commands.runOnce(
                                () -> {
                                    leftVelocitySamples.clear();
                                    leftVoltageSamples.clear();
                                    rightVelocitySamples.clear();
                                    rightVoltageSamples.clear();
                                }),

                        // Stop flywheels and wait for them to coast down
                        Commands.runOnce(
                                () -> {
                                    leftFlywheel.stop();
                                    rightFlywheel.stop();
                                }),
                        Commands.waitSeconds(FF_START_DELAY),

                        // Start timer
                        Commands.runOnce(timer::restart),

                        // Ramp voltage and collect data (flywheels have no position limits)
                        Commands.run(
                                () -> {
                                    double voltage = timer.get() * FLYWHEEL_RAMP_RATE;
                                    leftFlywheel.runVoltage(voltage);
                                    rightFlywheel.runVoltage(voltage);
                                    leftVelocitySamples.add(leftFlywheel.getVelocityRadPerSec());
                                    leftVoltageSamples.add(voltage);
                                    rightVelocitySamples.add(rightFlywheel.getVelocityRadPerSec());
                                    rightVoltageSamples.add(voltage);
                                },
                                leftFlywheel,
                                rightFlywheel))
                // When cancelled, calculate and print results
                .finallyDo(
                        () -> {
                            leftFlywheel.stop();
                            rightFlywheel.stop();
                            printCharacterizationResults(
                                    "Left Flywheel", leftVelocitySamples, leftVoltageSamples);
                            printCharacterizationResults(
                                    "Right Flywheel", rightVelocitySamples, rightVoltageSamples);
                        });
    }

    // ==================== TURRET CHARACTERIZATION ====================

    /**
     * Measures the velocity feedforward constants (kS and kV) for both turret motors. Characterizes
     * left and right turrets simultaneously, respecting soft limits.
     *
     * <p>This command:
     *
     * <ol>
     *   <li>Moves turrets to reverse soft limit position
     *   <li>Ramps voltage while collecting velocity samples
     *   <li>Stops when approaching forward soft limit
     *   <li>Calculates and prints kS/kV for each turret
     * </ol>
     *
     * @param turretManager The turret manager containing both shooting units
     * @return Command that characterizes both turrets
     */
    public static Command turretFeedforwardCharacterization(TurretManager turretManager) {
        // Sample storage for left turret
        List<Double> leftVelocitySamples = new LinkedList<>();
        List<Double> leftVoltageSamples = new LinkedList<>();

        // Sample storage for right turret
        List<Double> rightVelocitySamples = new LinkedList<>();
        List<Double> rightVoltageSamples = new LinkedList<>();

        Timer timer = new Timer();
        double marginRad = Math.toRadians(10.0);

        Turret leftTurret = turretManager.getLeftUnit().getTurret();
        Turret rightTurret = turretManager.getRightUnit().getTurret();

        return Commands.sequence(
                        // Reset data
                        Commands.runOnce(
                                () -> {
                                    leftVelocitySamples.clear();
                                    leftVoltageSamples.clear();
                                    rightVelocitySamples.clear();
                                    rightVoltageSamples.clear();
                                }),

                        // Move turrets to reverse soft limit (starting position for forward ramp)
                        Commands.runOnce(
                                () -> {
                                    leftTurret.setPosition(
                                            TurretConstants.getReverseSoftLimitRad(
                                                    leftTurret.getSide()));
                                    rightTurret.setPosition(
                                            TurretConstants.getReverseSoftLimitRad(
                                                    rightTurret.getSide()));
                                }),

                        // Wait for turrets to reach position
                        Commands.waitSeconds(FF_START_DELAY),

                        // Start timer
                        Commands.runOnce(timer::restart),

                        // Ramp positive voltage and collect data while sweeping toward forward
                        // limit
                        Commands.run(
                                        () -> {
                                            double voltage = timer.get() * TURRET_RAMP_RATE;

                                            // Apply voltage to both turrets
                                            leftTurret.runVoltage(voltage);
                                            rightTurret.runVoltage(voltage);

                                            // Collect positive-equivalent samples
                                            leftVelocitySamples.add(
                                                    Math.abs(leftTurret.getVelocityRadPerSec()));
                                            leftVoltageSamples.add(Math.abs(voltage));
                                            rightVelocitySamples.add(
                                                    Math.abs(rightTurret.getVelocityRadPerSec()));
                                            rightVoltageSamples.add(Math.abs(voltage));
                                        },
                                        turretManager) // TurretManager is the subsystem
                                .until(
                                        () -> {
                                            // Stop when both sides approach the forward soft
                                            // limit, or when timeout expires.
                                            boolean leftAtForward =
                                                    leftTurret.getPositionRad()
                                                            >= (TurretConstants
                                                                            .getForwardSoftLimitRad(
                                                                                    leftTurret
                                                                                            .getSide())
                                                                    - marginRad);
                                            boolean rightAtForward =
                                                    rightTurret.getPositionRad()
                                                            >= (TurretConstants
                                                                            .getForwardSoftLimitRad(
                                                                                    rightTurret
                                                                                            .getSide())
                                                                    - marginRad);
                                            return (leftAtForward && rightAtForward)
                                                    || timer.get() >= TURRET_SWEEP_TIMEOUT_SEC;
                                        }),
                        Commands.runOnce(
                                () -> {
                                    leftTurret.stop();
                                    rightTurret.stop();
                                }),
                        Commands.waitSeconds(0.25),

                        // Start timer
                        Commands.runOnce(timer::restart),

                        // Ramp negative voltage and collect data while sweeping back toward reverse
                        // limit
                        Commands.run(
                                        () -> {
                                            double voltage = -timer.get() * TURRET_RAMP_RATE;

                                            leftTurret.runVoltage(voltage);
                                            rightTurret.runVoltage(voltage);

                                            leftVelocitySamples.add(
                                                    Math.abs(leftTurret.getVelocityRadPerSec()));
                                            leftVoltageSamples.add(Math.abs(voltage));
                                            rightVelocitySamples.add(
                                                    Math.abs(rightTurret.getVelocityRadPerSec()));
                                            rightVoltageSamples.add(Math.abs(voltage));
                                        },
                                        turretManager)
                                .until(
                                        () -> {
                                            // Stop when both sides approach the reverse soft
                                            // limit, or when timeout expires.
                                            boolean leftAtReverse =
                                                    leftTurret.getPositionRad()
                                                            <= (TurretConstants
                                                                            .getReverseSoftLimitRad(
                                                                                    leftTurret
                                                                                            .getSide())
                                                                    + marginRad);
                                            boolean rightAtReverse =
                                                    rightTurret.getPositionRad()
                                                            <= (TurretConstants
                                                                            .getReverseSoftLimitRad(
                                                                                    rightTurret
                                                                                            .getSide())
                                                                    + marginRad);
                                            return (leftAtReverse && rightAtReverse)
                                                    || timer.get() >= TURRET_SWEEP_TIMEOUT_SEC;
                                        }))
                .finallyDo(
                        () -> {
                            // Stop motors
                            leftTurret.stop();
                            rightTurret.stop();

                            // Calculate and print results
                            printCharacterizationResults(
                                    "Left Turret", leftVelocitySamples, leftVoltageSamples);
                            printCharacterizationResults(
                                    "Right Turret", rightVelocitySamples, rightVoltageSamples);
                        });
    }

    // ==================== HELPER METHODS ====================

    /**
     * Calculates and prints kS and kV from collected samples using least squares regression.
     *
     * @param name Name of the mechanism for output
     * @param velocitySamples List of velocity samples (rad/s)
     * @param voltageSamples List of corresponding voltage samples (V)
     */
    private static void printCharacterizationResults(
            String name, List<Double> velocitySamples, List<Double> voltageSamples) {

        int n = velocitySamples.size();
        if (n < 10) {
            System.out.println("********** " + name + " FF Characterization FAILED **********");
            System.out.println("\tInsufficient samples: " + n + " (minimum 10 required)");
            return;
        }

        // Linear regression: voltage = kS + kV * velocity
        // Rearranged: y = kS + kV * x where x=velocity, y=voltage
        double sumX = 0.0;
        double sumY = 0.0;
        double sumXY = 0.0;
        double sumX2 = 0.0;

        for (int i = 0; i < n; i++) {
            double x = velocitySamples.get(i);
            double y = voltageSamples.get(i);
            sumX += x;
            sumY += y;
            sumXY += x * y;
            sumX2 += x * x;
        }

        double denominator = n * sumX2 - sumX * sumX;
        if (Math.abs(denominator) < 1e-9) {
            System.out.println("********** " + name + " FF Characterization FAILED **********");
            System.out.println("\tDenominator too small (no velocity variation)");
            return;
        }

        double kS = (sumY * sumX2 - sumX * sumXY) / denominator;
        double kV = (n * sumXY - sumX * sumY) / denominator;

        NumberFormat formatter = new DecimalFormat("#0.00000");
        System.out.println("********** " + name + " FF Characterization Results **********");
        System.out.println("\tkS: " + formatter.format(kS));
        System.out.println("\tkV: " + formatter.format(kV));
        System.out.println("\tSamples collected: " + n);
    }
}
