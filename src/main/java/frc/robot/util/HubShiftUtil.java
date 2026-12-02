package frc.robot.util;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.subsystems.shooter.ShooterSetpoints;
import java.util.Optional;
import java.util.function.Supplier;

/**
 * Tracks the current hub shift state during a match, including active/inactive scoring periods.
 *
 * <p>The 2026 game "Rebuilt" features alternating active/inactive hub shifts during teleop. This
 * utility determines the current shift, elapsed/remaining time, and whether scoring is active based
 * on which alliance won autonomous.
 *
 * <p>Adapted from FRC 6328 Mechanical Advantage's open-source implementation.
 *
 * @see <a href="https://github.com/Mechanical-Advantage/RobotCode2026Public">6328 2026 Code</a>
 */
public class HubShiftUtil {

    /** Enumeration of all possible shift states during a match. */
    public enum ShiftState {
        TRANSITION,
        SHIFT1,
        SHIFT2,
        SHIFT3,
        SHIFT4,
        ENDGAME,
        AUTO,
        DISABLED
    }

    /** Immutable snapshot of the current shift state. */
    public record ShiftInfo(
            ShiftState currentShift, double elapsedTime, double remainingTime, boolean active) {}

    // Shift timing boundaries (seconds into teleop)
    private static final double[] SHIFT_START_TIMES = {0.0, 10.0, 35.0, 60.0, 85.0, 110.0};
    private static final double[] SHIFT_END_TIMES = {10.0, 35.0, 60.0, 85.0, 110.0, 140.0};

    // Scoring delay fudge factors for the shifted schedule
    private static final double MIN_FUEL_COUNT_DELAY = 1.0;
    private static final double MAX_FUEL_COUNT_DELAY = 2.0;
    private static final double SHIFT_END_FUEL_COUNT_EXTENSION = 3.0;

    // Time-of-flight bounds from shooter setpoints
    private static final double MIN_TIME_OF_FLIGHT =
            ShooterSetpoints.TIME_OF_FLIGHT_MAP.get(ShooterSetpoints.MIN_SHOOTING_DISTANCE);
    private static final double MAX_TIME_OF_FLIGHT =
            ShooterSetpoints.TIME_OF_FLIGHT_MAP.get(ShooterSetpoints.MAX_SHOOTING_DISTANCE);

    // Fudge factors: negative means "start early", positive means "extend past"
    private static final double APPROACHING_ACTIVE_FUDGE =
            -1.0 * (MIN_TIME_OF_FLIGHT + MIN_FUEL_COUNT_DELAY);
    private static final double ENDING_ACTIVE_FUDGE =
            SHIFT_END_FUEL_COUNT_EXTENSION + -1.0 * (MAX_TIME_OF_FLIGHT + MAX_FUEL_COUNT_DELAY);

    public static final double AUTO_END_TIME = 20.0;
    public static final double TELEOP_DURATION = 140.0;

    // Schedule patterns: true = active scoring, false = inactive
    private static final boolean[] ACTIVE_SCHEDULE = {true, true, false, true, false, true};
    private static final boolean[] INACTIVE_SCHEDULE = {true, false, true, false, true, true};

    private static final double TIME_RESET_THRESHOLD = 3.0;

    private static final Timer shiftTimer = new Timer();
    private static double shiftTimerOffset = 0.0;
    private static Supplier<Optional<Boolean>> allianceWinOverride = Optional::empty;

    private HubShiftUtil() {}

    /**
     * Sets an override supplier for which alliance won auto.
     *
     * @param override supplier returning empty for FMS default, true for "our alliance lost auto"
     *     (opponent goes first), false for "our alliance won auto"
     */
    public static void setAllianceWinOverride(Supplier<Optional<Boolean>> override) {
        allianceWinOverride = override;
    }

    public static Optional<Boolean> getAllianceWinOverride() {
        return allianceWinOverride.get();
    }

    /**
     * Returns the alliance that is active FIRST in teleop (the alliance that lost auto).
     *
     * <p>Uses FMS game-specific message when available, falls back to override or default.
     */
    public static Alliance getFirstActiveAlliance() {
        var alliance = DriverStation.getAlliance().orElse(Alliance.Blue);

        // Check override
        var winOverride = getAllianceWinOverride();
        if (winOverride.isPresent()) {
            return winOverride.get()
                    ? (alliance == Alliance.Blue ? Alliance.Red : Alliance.Blue)
                    : alliance;
        }

        // Check FMS game-specific message
        String message = DriverStation.getGameSpecificMessage();
        if (!message.isEmpty()) {
            char character = message.charAt(0);
            if (character == 'R') {
                return Alliance.Blue; // Red won auto, so Blue is first active
            } else if (character == 'B') {
                return Alliance.Red; // Blue won auto, so Red is first active
            }
        }

        // Default: assume opponent alliance is first active
        return alliance == Alliance.Blue ? Alliance.Red : Alliance.Blue;
    }

    /** Starts/restarts the shift timer. Call at the beginning of teleop. */
    public static void initialize() {
        shiftTimerOffset = 0;
        shiftTimer.restart();
    }

    /** Returns the schedule for the current alliance. */
    private static boolean[] getSchedule() {
        Alliance startAlliance = getFirstActiveAlliance();
        return startAlliance == DriverStation.getAlliance().orElse(Alliance.Blue)
                ? ACTIVE_SCHEDULE
                : INACTIVE_SCHEDULE;
    }

    private static ShiftInfo getShiftInfo(
            boolean[] schedule, double[] startTimes, double[] endTimes) {
        double timerValue = shiftTimer.get();
        double currentTime = timerValue - shiftTimerOffset;
        double stateTimeElapsed = currentTime;
        double stateTimeRemaining = 0.0;
        boolean active = false;
        ShiftState currentShift = ShiftState.DISABLED;

        if (DriverStation.isAutonomousEnabled()) {
            stateTimeElapsed = currentTime;
            stateTimeRemaining = AUTO_END_TIME - currentTime;
            active = true;
            currentShift = ShiftState.AUTO;
        } else if (DriverStation.isEnabled()) {
            double fieldTeleopTime = TELEOP_DURATION - DriverStation.getMatchTime();

            // Sync timer with FMS if drift exceeds threshold
            if (Math.abs(fieldTeleopTime - currentTime) >= TIME_RESET_THRESHOLD
                    && fieldTeleopTime <= 135
                    && DriverStation.isFMSAttached()) {
                shiftTimerOffset += currentTime - fieldTeleopTime;
                currentTime = timerValue - shiftTimerOffset;
            }

            int currentShiftIndex = -1;
            for (int i = 0; i < startTimes.length; i++) {
                if (currentTime >= startTimes[i] && currentTime < endTimes[i]) {
                    currentShiftIndex = i;
                    break;
                }
            }
            if (currentShiftIndex < 0) {
                // Past last shift boundary, assume endgame
                currentShiftIndex = startTimes.length - 1;
            }

            stateTimeElapsed = currentTime - startTimes[currentShiftIndex];
            stateTimeRemaining = endTimes[currentShiftIndex] - currentTime;

            // Combine elapsed time with previous shift if same active state
            if (currentShiftIndex > 0
                    && schedule[currentShiftIndex] == schedule[currentShiftIndex - 1]) {
                stateTimeElapsed = currentTime - startTimes[currentShiftIndex - 1];
            }

            // Combine remaining time with next shift if same active state
            if (currentShiftIndex < endTimes.length - 1
                    && schedule[currentShiftIndex] == schedule[currentShiftIndex + 1]) {
                stateTimeRemaining = endTimes[currentShiftIndex + 1] - currentTime;
            }

            active = schedule[currentShiftIndex];
            currentShift = ShiftState.values()[currentShiftIndex];
        }

        return new ShiftInfo(currentShift, stateTimeElapsed, stateTimeRemaining, active);
    }

    /** Returns shift info using exact official timing boundaries. */
    public static ShiftInfo getOfficialShiftInfo() {
        return getShiftInfo(getSchedule(), SHIFT_START_TIMES, SHIFT_END_TIMES);
    }

    /**
     * Returns shift info with timing fudged to account for ball time-of-flight and scoring delay.
     *
     * <p>Active periods end earlier (to stop shooting before shift ends) and inactive periods start
     * earlier (to begin shooting before the next active shift).
     */
    public static ShiftInfo getShiftedShiftInfo() {
        boolean[] schedule = getSchedule();

        // Determine fudge direction based on whether we start active
        if (schedule[1]) {
            // Starting active
            double[] shiftedStarts = {
                0.0,
                10.0,
                35.0 + ENDING_ACTIVE_FUDGE,
                60.0 + APPROACHING_ACTIVE_FUDGE,
                85.0 + ENDING_ACTIVE_FUDGE,
                110.0 + APPROACHING_ACTIVE_FUDGE
            };
            double[] shiftedEnds = {
                10.0,
                35.0 + ENDING_ACTIVE_FUDGE,
                60.0 + APPROACHING_ACTIVE_FUDGE,
                85.0 + ENDING_ACTIVE_FUDGE,
                110.0 + APPROACHING_ACTIVE_FUDGE,
                140.0
            };
            return getShiftInfo(schedule, shiftedStarts, shiftedEnds);
        }

        // Starting inactive
        double[] shiftedStarts = {
            0.0,
            10.0 + ENDING_ACTIVE_FUDGE,
            35.0 + APPROACHING_ACTIVE_FUDGE,
            60.0 + ENDING_ACTIVE_FUDGE,
            85.0 + APPROACHING_ACTIVE_FUDGE,
            110.0
        };
        double[] shiftedEnds = {
            10.0 + ENDING_ACTIVE_FUDGE,
            35.0 + APPROACHING_ACTIVE_FUDGE,
            60.0 + ENDING_ACTIVE_FUDGE,
            85.0 + APPROACHING_ACTIVE_FUDGE,
            110.0,
            140.0
        };
        return getShiftInfo(schedule, shiftedStarts, shiftedEnds);
    }
}
