package frc.robot.subsystems.led;

public enum LedState {
    DRIVER_CONTROL(LedConstants.COLOR_WHITE, false, false),
    INTAKING(LedConstants.COLOR_BLUE, false, false),
    SHOOTING_READY(LedConstants.COLOR_ORANGE, false, false),
    SHOOTING_FEEDING(LedConstants.COLOR_GREEN, true, false),
    AUTOPATH_ACTIVE(LedConstants.COLOR_WHITE, true, false),
    DISABLED(LedConstants.COLOR_OFF, false, true);

    private final int[] rgb;
    private final boolean flashing;
    private final boolean rainbow;

    LedState(int[] rgb, boolean flashing, boolean rainbow) {
        this.rgb = rgb;
        this.flashing = flashing;
        this.rainbow = rainbow;
    }

    public int getRed() {
        return rgb[0];
    }

    public int getGreen() {
        return rgb[1];
    }

    public int getBlue() {
        return rgb[2];
    }

    public boolean isFlashing() {
        return flashing;
    }

    public boolean isRainbow() {
        return rainbow;
    }
}
