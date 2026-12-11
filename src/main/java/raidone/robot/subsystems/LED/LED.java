
package raidone.robot.subsystems.LED;

import com.ctre.phoenix.led.CANdle;
import com.ctre.phoenix.led.CANdle.VBatOutputMode;
import com.ctre.phoenix.led.CANdle.LEDStripType;
import com.ctre.phoenix.led.CANdleConfiguration;

import com.ctre.phoenix.led.RainbowAnimation;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Subsystem;

public class LED implements Subsystem {

    private CANdle candle;

    private boolean strobeAlternate = false;
    private Timer strobeTimer = new Timer();

    /**
     * Constructor for the LED subsystem
     */
    public LED() {
        this.candle = new CANdle(LEDConstants.CANdle.CAN_ID, LEDConstants.BASE_CANIVORE);

        applyCandleConfig();

        strobeTimer.start();
    }

    public void tier3() {
        if (strobeTimer.hasElapsed(LEDConstants.Tier3Interval)) {
            if (strobeAlternate) {
                candle.setLEDs(0, 0, 0);
                candle.setLEDs(0, 255, 90);
                candle.setLEDs(0, 0, 0);
                candle.setLEDs(0, 255, 90);

            } else {
                candle.setLEDs(0, 255, 90);
                candle.setLEDs(0, 0, 0);
                candle.setLEDs(0, 255, 90);
                candle.setLEDs(0, 0, 0);
            }

            strobeAlternate = !strobeAlternate;
            strobeTimer.reset();
        }
    }

    public void tier2() {
        if (strobeTimer.hasElapsed(LEDConstants.Tier2Interval)) {
            if (strobeAlternate) {
                candle.setLEDs(0, 0, 0);
                candle.setLEDs(0, 255, 90);
                candle.setLEDs(0, 0, 0);
                candle.setLEDs(0, 255, 90);

            } else {
                candle.setLEDs(0, 255, 90);
                candle.setLEDs(0, 0, 0);
                candle.setLEDs(0, 255, 90);
                candle.setLEDs(0, 0, 0);
            }

            strobeAlternate = !strobeAlternate;
            strobeTimer.reset();
        }
    }

    public void tier1() {
        if (strobeTimer.hasElapsed(LEDConstants.Tier1Interval)) {
            if (strobeAlternate) {
                candle.setLEDs(0, 0, 0);
                candle.setLEDs(0, 255, 90);
                candle.setLEDs(0, 0, 0);
                candle.setLEDs(0, 255, 90);

            } else {
                candle.setLEDs(0, 255, 90);
                candle.setLEDs(0, 0, 0);
                candle.setLEDs(0, 255, 90);
                candle.setLEDs(0, 0, 0);
                
            }

            strobeAlternate = !strobeAlternate;
            strobeTimer.reset();
        }
    }

    public void climbReady() {
        candle.setLEDs(0, 255, 0);
    }

    public void intake() {
        if (strobeTimer.hasElapsed(LEDConstants.IntakeInterval)) {
            if (strobeAlternate) {
                candle.setLEDs(0, 0, 0);
                candle.setLEDs(0, 255, 90);
                candle.setLEDs(0, 0, 0);
                candle.setLEDs(0, 255, 90);

            } else {
                candle.setLEDs(0, 255, 90);
                candle.setLEDs(0, 0, 0);
                candle.setLEDs(0, 255, 90);
                candle.setLEDs(0, 0, 0);
            }

            strobeAlternate = !strobeAlternate;
            strobeTimer.reset();
        }
    }

    public void moving() {

        candle.setLEDs(255, 80, 50);

    }

    public void home() {

        candle.setLEDs(0, 255, 90);

    }

    /**
     * Clears CAndle animaitons
     */
    public void resetAnimation() {
        candle.clearAnimation(0);
        candle.clearAnimation(1);

    }

    /**
     * Plays the match end animation
     */
    public void matchEndAnimation() {
        candle.clearAnimation(0);
        candle.clearAnimation(1);
        candle.animate(new RainbowAnimation(255, 0.75, -1));
    }

    /**
     * Sets the LED to red, green, blue in alternating sequence
     */
    private void testCandleSequence() {
        candle.setLEDs(255, 0, 0, 0, 0, 5);
        candle.setLEDs(0, 255, 0, 0, 5, 5);
        candle.setLEDs(0, 0, 255, 0, 10, 5);
        candle.setLEDs(255, 0, 0, 0, 15, 5);
        candle.setLEDs(0, 255, 0, 0, 20, 5);
        candle.setLEDs(0, 0, 255, 0, 25, 5);
        candle.setLEDs(255, 0, 0, 0, 30, 5);
        candle.setLEDs(0, 255, 0, 0, 35, 5);
        candle.setLEDs(0, 0, 255, 0, 40, 5);
        candle.setLEDs(255, 0, 0, 0, 45, 5);
        candle.setLEDs(0, 255, 0, 0, 50, 5);
        candle.setLEDs(0, 0, 255, 0, 55, 5);
        candle.setLEDs(255, 0, 0, 0, 60, 5);
    }

    /**
     * Gets a {@link CANdleConfiguration} for the CANdle LED strip
     *
     * @return A {@link CANdleConfiguration} for the CANdle LED strip
     */
    private void applyCandleConfig() {

        CANdleConfiguration configAll = new CANdleConfiguration();
        configAll.statusLedOffWhenActive = false;
        configAll.disableWhenLOS = false;
        configAll.brightnessScalar = 1.0;
        configAll.stripType = LEDStripType.GRB;
        configAll.vBatOutputMode = VBatOutputMode.On;
        candle.configAllSettings(configAll, 100);

    }

}