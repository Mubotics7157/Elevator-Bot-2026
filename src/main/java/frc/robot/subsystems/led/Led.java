package frc.robot.subsystems.led;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.spindexer.Spindexer;
import frc.robot.subsystems.superstructure.Superstructure;
import frc.robot.subsystems.superstructure.Superstructure.Goal;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

public class Led extends SubsystemBase {
    private final LedIO io;
    private final LedIOInputsAutoLogged inputs = new LedIOInputsAutoLogged();

    private final Superstructure superstructure;
    private final Spindexer spindexer;
    private final BooleanSupplier isPathfindingActive;

    private LedState currentState = LedState.DISABLED;

    public Led(
            LedIO io,
            Superstructure superstructure,
            Spindexer spindexer,
            BooleanSupplier isPathfindingActive) {
        this.io = io;
        this.superstructure = superstructure;
        this.spindexer = spindexer;
        this.isPathfindingActive = isPathfindingActive;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Led", inputs);

        LedState newState = determineState();

        Logger.recordOutput("Led/CurrentState", newState.toString());
        Logger.recordOutput("Led/Connected", inputs.connected);

        applyState(newState);

        currentState = newState;
    }

    private LedState determineState() {
        // Priority 1: Disabled shows rainbow
        if (DriverStation.isDisabled()) {
            return LedState.DISABLED;
        }

        // Priority 2: Check superstructure goal
        Goal goal = superstructure.getCurrentGoal();

        if (goal == Goal.INTAKING) {
            return LedState.INTAKING;
        }

        if (goal == Goal.SHOOTING) {
            if (spindexer.isRunning()) {
                return LedState.SHOOTING_FEEDING;
            } else {
                return LedState.SHOOTING_READY;
            }
        }

        // Priority 3: Autopath active
        if (DriverStation.isTeleop() && isPathfindingActive.getAsBoolean()) {
            return LedState.AUTOPATH_ACTIVE;
        }

        // Default: Driver in control
        return LedState.DRIVER_CONTROL;
    }

    private void applyState(LedState state) {
        if (state.isRainbow()) {
            io.setRainbow(LedConstants.RAINBOW_SPEED, 1.0);
            return;
        }

        if (state.isFlashing()) {
            io.setStrobe(state.getRed(), state.getGreen(), state.getBlue());
            return;
        }

        // Solid color
        io.setColor(state.getRed(), state.getGreen(), state.getBlue());
    }

    public LedState getCurrentState() {
        return currentState;
    }
}
