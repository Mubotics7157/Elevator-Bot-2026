package frc.robot.subsystems.led;

import org.littletonrobotics.junction.AutoLog;

public interface LedIO {
    @AutoLog
    class LedIOInputs {
        public boolean connected = false;
        public double voltage5V = 0.0;
        public double current = 0.0;
        public double temperature = 0.0;
    }

    default void updateInputs(LedIOInputs inputs) {}

    default void setColor(int r, int g, int b) {}

    default void setOff() {}

    default void setRainbow(double speed, double brightness) {}

    default void setStrobe(int r, int g, int b) {}

    default void clearAnimations() {}
}
