package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeConstants;
import java.text.DecimalFormat;
import java.text.NumberFormat;
import java.util.LinkedList;
import java.util.List;

/** Characterization commands for the intake subsystem. */
public final class IntakeCommands {

    private static final double START_DELAY_SEC = 1.5;

    private static final double ROLLER_RAMP_VOLTS_PER_SEC = 1.0;
    private static final double ROLLER_MAX_VOLTS = 10.0;

    private static final double ARM_RAMP_VOLTS_PER_SEC = 0.5;
    private static final double ARM_MAX_VOLTS = 6.0;
    private static final double ARM_SWEEP_TIMEOUT_SEC = 4.0;
    private static final double ARM_STOW_MARGIN_RAD = Math.toRadians(5.0);
    private static final double ARM_DEPLOY_MARGIN_RAD = Math.toRadians(5.0);
    private static final double ARM_VOLTAGE_SIGN = 1.0;

    private IntakeCommands() {}

    /** Characterizes intake roller feedforward using a voltage ramp. */
    public static Command rollerFeedforwardCharacterization(Intake intake) {
        List<Double> velocitySamples = new LinkedList<>();
        List<Double> voltageSamples = new LinkedList<>();
        Timer timer = new Timer();

        double rampDurationSec = ROLLER_MAX_VOLTS / ROLLER_RAMP_VOLTS_PER_SEC;

        return Commands.sequence(
                        Commands.runOnce(
                                () -> {
                                    velocitySamples.clear();
                                    voltageSamples.clear();
                                }),
                        Commands.runOnce(intake::stop),
                        Commands.waitSeconds(START_DELAY_SEC),
                        Commands.runOnce(timer::restart),
                        Commands.run(
                                        () -> {
                                            double volts =
                                                    Math.min(
                                                            ROLLER_MAX_VOLTS,
                                                            timer.get()
                                                                    * ROLLER_RAMP_VOLTS_PER_SEC);
                                            // Use a high velocity setpoint to drive the motor
                                            // The actual voltage applied will be logged
                                            intake.setRollerVelocity(volts * 10.0);
                                            velocitySamples.add(
                                                    intake.getRollerVelocityRadPerSec());
                                            voltageSamples.add(intake.getRollerVoltage());
                                        },
                                        intake)
                                .until(() -> timer.get() >= rampDurationSec + 0.5))
                .finallyDo(
                        () -> {
                            intake.stop();
                            printCharacterizationResults(
                                    "Intake Roller", velocitySamples, voltageSamples);
                        });
    }

    /** Characterizes intake arm feedforward using voltage control. */
    public static Command armFeedforwardCharacterization(Intake intake) {
        List<Double> velocitySamples = new LinkedList<>();
        List<Double> voltageSamples = new LinkedList<>();
        Timer timer = new Timer();

        return Commands.sequence(
                        Commands.runOnce(
                                () -> {
                                    velocitySamples.clear();
                                    voltageSamples.clear();
                                }),
                        Commands.runOnce(
                                () -> intake.setArmPosition(IntakeConstants.ARM_DEPLOYED_POSITION)),
                        Commands.waitSeconds(START_DELAY_SEC),
                        Commands.runOnce(timer::restart),
                        Commands.run(
                                        () -> {
                                            double volts =
                                                    Math.min(
                                                                    ARM_MAX_VOLTS,
                                                                    timer.get()
                                                                            * ARM_RAMP_VOLTS_PER_SEC)
                                                            * ARM_VOLTAGE_SIGN;
                                            intake.runArmVoltage(volts);
                                            velocitySamples.add(
                                                    Math.abs(intake.getArmVelocityRadPerSec()));
                                            voltageSamples.add(Math.abs(intake.getArmVoltage()));
                                        },
                                        intake)
                                .until(
                                        () ->
                                                timer.get() >= ARM_SWEEP_TIMEOUT_SEC
                                                        || intake.getArmPositionRad()
                                                                >= IntakeConstants
                                                                                .ARM_STOWED_POSITION
                                                                        - ARM_STOW_MARGIN_RAD),
                        Commands.runOnce(intake::stopArm),
                        Commands.waitSeconds(0.25),
                        Commands.runOnce(timer::restart),
                        Commands.run(
                                        () -> {
                                            double volts =
                                                    -Math.min(
                                                                    ARM_MAX_VOLTS,
                                                                    timer.get()
                                                                            * ARM_RAMP_VOLTS_PER_SEC)
                                                            * ARM_VOLTAGE_SIGN;
                                            intake.runArmVoltage(volts);
                                            velocitySamples.add(
                                                    Math.abs(intake.getArmVelocityRadPerSec()));
                                            voltageSamples.add(Math.abs(intake.getArmVoltage()));
                                        },
                                        intake)
                                .until(
                                        () ->
                                                timer.get() >= ARM_SWEEP_TIMEOUT_SEC
                                                        || intake.getArmPositionRad()
                                                                <= IntakeConstants
                                                                                .ARM_DEPLOYED_POSITION
                                                                        + ARM_DEPLOY_MARGIN_RAD))
                .finallyDo(
                        () -> {
                            intake.stopArm();
                            intake.setArmPosition(IntakeConstants.ARM_STOWED_POSITION);
                            printCharacterizationResults(
                                    "Intake Arm", velocitySamples, voltageSamples);
                        });
    }

    private static void printCharacterizationResults(
            String name, List<Double> velocitySamples, List<Double> voltageSamples) {
        int n = velocitySamples.size();
        if (n < 10) {
            System.out.println("********** " + name + " FF Characterization FAILED **********");
            System.out.println("\tInsufficient samples: " + n + " (minimum 10 required)");
            return;
        }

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
