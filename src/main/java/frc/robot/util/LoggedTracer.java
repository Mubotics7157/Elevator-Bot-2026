package frc.robot.util;

import edu.wpi.first.wpilibj.Timer;
import org.littletonrobotics.junction.Logger;

/** Utility class for logging elapsed time between named epochs. */
public final class LoggedTracer {
    private static double startTimeSec = -1.0;

    private LoggedTracer() {}

    /** Resets the epoch timer. */
    public static void reset() {
        startTimeSec = Timer.getFPGATimestamp();
    }

    /** Records elapsed time (ms) since the previous reset/record and starts a new epoch. */
    public static void record(String epochName) {
        double nowSec = Timer.getFPGATimestamp();
        Logger.recordOutput("LoggedTracer/" + epochName + "MS", (nowSec - startTimeSec) * 1000.0);
        startTimeSec = nowSec;
    }
}
