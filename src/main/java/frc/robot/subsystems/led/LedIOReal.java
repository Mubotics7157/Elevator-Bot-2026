package frc.robot.subsystems.led;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.RainbowAnimation;
import com.ctre.phoenix6.controls.SolidColor;
import com.ctre.phoenix6.controls.StrobeAnimation;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.signals.RGBWColor;
import com.ctre.phoenix6.signals.StripTypeValue;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

public class LedIOReal implements LedIO {
    private final CANdle candle;

    // Control requests
    private final SolidColor solidColorRequest;
    private final RainbowAnimation rainbowRequest;
    private final StrobeAnimation strobeRequest;

    // Status signals
    private final StatusSignal<Voltage> voltage5V;
    private final StatusSignal<Current> supplyCurrent;
    private final StatusSignal<Temperature> temperature;

    // State tracking to avoid redundant CAN writes
    private int currentR = -1;
    private int currentG = -1;
    private int currentB = -1;
    private boolean isAnimating = false;

    public LedIOReal() {
        candle = new CANdle(LedConstants.CANDLE_ID, LedConstants.CAN_BUS);

        // Configure CANdle
        CANdleConfiguration config = new CANdleConfiguration();
        config.LED.StripType = StripTypeValue.GRB;
        config.LED.BrightnessScalar = 1.0;
        candle.getConfigurator().apply(config);

        // Initialize control requests
        int totalLeds = LedConstants.CANDLE_ONBOARD_LED_COUNT + LedConstants.LED_COUNT;
        solidColorRequest = new SolidColor(0, totalLeds - 1);
        rainbowRequest =
                new RainbowAnimation(0, totalLeds - 1)
                        .withBrightness(1.0)
                        .withFrameRate(LedConstants.RAINBOW_SPEED * 100);
        strobeRequest =
                new StrobeAnimation(0, totalLeds - 1)
                        .withFrameRate(1.0 / LedConstants.FLASH_PERIOD_SECONDS);

        // Get status signals
        voltage5V = candle.getFiveVRailVoltage();
        supplyCurrent = candle.getOutputCurrent();
        temperature = candle.getDeviceTemp();

        // Set update frequencies
        voltage5V.setUpdateFrequency(LedConstants.STATUS_SIGNAL_UPDATE_FREQUENCY_HZ);
        supplyCurrent.setUpdateFrequency(LedConstants.STATUS_SIGNAL_UPDATE_FREQUENCY_HZ);
        temperature.setUpdateFrequency(LedConstants.STATUS_SIGNAL_UPDATE_FREQUENCY_HZ);

        candle.optimizeBusUtilization();
    }

    @Override
    public void updateInputs(LedIOInputs inputs) {
        voltage5V.refresh();
        supplyCurrent.refresh();
        temperature.refresh();

        inputs.connected = voltage5V.getStatus().isOK();
        inputs.voltage5V = voltage5V.getValueAsDouble();
        inputs.current = supplyCurrent.getValueAsDouble();
        inputs.temperature = temperature.getValueAsDouble();
    }

    @Override
    public void setColor(int r, int g, int b) {
        if (r == currentR && g == currentG && b == currentB && !isAnimating) {
            return;
        }

        candle.setControl(solidColorRequest.withColor(new RGBWColor(r, g, b)));

        currentR = r;
        currentG = g;
        currentB = b;
        isAnimating = false;
    }

    @Override
    public void setOff() {
        setColor(0, 0, 0);
    }

    @Override
    public void setRainbow(double speed, double brightness) {
        if (isAnimating) {
            return;
        }

        candle.setControl(rainbowRequest.withBrightness(brightness).withFrameRate(speed * 100));

        currentR = -1;
        currentG = -1;
        currentB = -1;
        isAnimating = true;
    }

    @Override
    public void setStrobe(int r, int g, int b) {
        candle.setControl(strobeRequest.withColor(new RGBWColor(r, g, b)));

        currentR = -1;
        currentG = -1;
        currentB = -1;
        isAnimating = true;
    }

    @Override
    public void clearAnimations() {
        isAnimating = false;
    }
}
