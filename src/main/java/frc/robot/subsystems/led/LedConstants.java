package frc.robot.subsystems.led;

public final class LedConstants {
    private LedConstants() {}

    // Hardware configuration
    public static final int CANDLE_ID = 30;
    public static final String CAN_BUS = "swerve";

    // LED strip configuration
    public static final int LED_COUNT = 60; // Adjust to actual strip length
    public static final int CANDLE_ONBOARD_LED_COUNT = 8;

    // Animation timing
    public static final double FLASH_PERIOD_SECONDS = 0.25;
    public static final double RAINBOW_SPEED = 0.5;

    // RGB color definitions
    public static final int[] COLOR_WHITE = {255, 255, 255};
    public static final int[] COLOR_BLUE = {0, 0, 255};
    public static final int[] COLOR_ORANGE = {255, 165, 0};
    public static final int[] COLOR_GREEN = {0, 255, 0};
    public static final int[] COLOR_OFF = {0, 0, 0};

    // Status signal update frequency
    public static final double STATUS_SIGNAL_UPDATE_FREQUENCY_HZ = 50.0;
}
