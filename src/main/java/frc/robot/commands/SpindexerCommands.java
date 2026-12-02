package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.spindexer.Spindexer;
import java.text.DecimalFormat;
import java.text.NumberFormat;
import java.util.LinkedList;
import java.util.List;

/** Characterization commands for the spindexer subsystem. */
public final class SpindexerCommands {

    private static final double START_DELAY_SEC = 1.5;

    private static final double SPINDEXER_RAMP_VEL_PER_SEC = 10.0; // rad/s per second
    private static final double SPINDEXER_MAX_VEL = 100.0; // rad/s

    private static final double FEEDER_RAMP_VEL_PER_SEC = 10.0; // rad/s per second
    private static final double FEEDER_MAX_VEL = 100.0; // rad/s

    private SpindexerCommands() {}

    /** Characterizes the main spindexer wheel feedforward using velocity ramp. */
    public static Command wheelFeedforwardCharacterization(Spindexer spindexer) {
        List<Double> velocitySamples = new LinkedList<>();
        List<Double> voltageSamples = new LinkedList<>();
        Timer timer = new Timer();

        double rampDurationSec = SPINDEXER_MAX_VEL / SPINDEXER_RAMP_VEL_PER_SEC;

        return Commands.sequence(
                        Commands.runOnce(
                                () -> {
                                    velocitySamples.clear();
                                    voltageSamples.clear();
                                }),
                        Commands.runOnce(spindexer::stop),
                        Commands.waitSeconds(START_DELAY_SEC),
                        Commands.runOnce(timer::restart),
                        Commands.run(
                                        () -> {
                                            double velocitySetpoint =
                                                    Math.min(
                                                            SPINDEXER_MAX_VEL,
                                                            timer.get()
                                                                    * SPINDEXER_RAMP_VEL_PER_SEC);
                                            spindexer.setSpindexerVelocity(velocitySetpoint);
                                            velocitySamples.add(
                                                    spindexer.getSpindexerVelocityRadPerSec());
                                            voltageSamples.add(spindexer.getSpindexerVoltage());
                                        },
                                        spindexer)
                                .until(() -> timer.get() >= rampDurationSec + 0.5))
                .finallyDo(
                        () -> {
                            spindexer.stop();
                            printCharacterizationResults(
                                    "Spindexer Wheel", velocitySamples, voltageSamples);
                        });
    }

    /** Characterizes feeder feedforward using velocity ramp. */
    public static Command feederFeedforwardCharacterization(Spindexer spindexer) {
        List<Double> velocitySamples = new LinkedList<>();
        List<Double> voltageSamples = new LinkedList<>();
        Timer timer = new Timer();

        double rampDurationSec = FEEDER_MAX_VEL / FEEDER_RAMP_VEL_PER_SEC;

        return Commands.sequence(
                        Commands.runOnce(
                                () -> {
                                    velocitySamples.clear();
                                    voltageSamples.clear();
                                }),
                        Commands.runOnce(spindexer::stop),
                        Commands.waitSeconds(START_DELAY_SEC),
                        Commands.runOnce(timer::restart),
                        Commands.run(
                                        () -> {
                                            double velocitySetpoint =
                                                    Math.min(
                                                            FEEDER_MAX_VEL,
                                                            timer.get() * FEEDER_RAMP_VEL_PER_SEC);
                                            spindexer.setFeedersVelocity(velocitySetpoint);
                                            double avgVelocity =
                                                    (spindexer.getLeftFeederVelocityRadPerSec()
                                                                    + spindexer
                                                                            .getRightFeederVelocityRadPerSec())
                                                            / 2.0;
                                            double avgVoltage =
                                                    (spindexer.getLeftFeederVoltage()
                                                                    + spindexer
                                                                            .getRightFeederVoltage())
                                                            / 2.0;
                                            velocitySamples.add(avgVelocity);
                                            voltageSamples.add(avgVoltage);
                                        },
                                        spindexer)
                                .until(() -> timer.get() >= rampDurationSec + 0.5))
                .finallyDo(
                        () -> {
                            spindexer.stop();
                            printCharacterizationResults(
                                    "Feeders", velocitySamples, voltageSamples);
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
