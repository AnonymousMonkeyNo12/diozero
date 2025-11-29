package com.diozero.devices;

/*-
 * #%L
 * Organisation: diozero
 * Project:      diozero - Core
 * Filename:     MaxBotixMaxSonarEZ.java
 * 
 * This file is part of the diozero project. More information about this project
 * can be found at https://www.diozero.com/.
 * %%
 * Copyright (C) 2016 - 2025 diozero
 * %%
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 * 
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 * 
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 * #L%
 */

import org.tinylog.Logger;

import com.diozero.api.DigitalInputDevice;
import com.diozero.api.DigitalOutputDevice;
import com.diozero.api.GpioEventTrigger;
import com.diozero.api.GpioPullUpDown;
import com.diozero.api.RuntimeIOException;
import com.diozero.internal.spi.GpioDeviceFactoryInterface;
import com.diozero.sbc.DeviceFactoryHelper;
import com.diozero.util.SleepUtil;

/**
 * MaxBotix LV-MaxSonar-EZ Series Ultrasonic Range Finder driver using pulse width output.
 * <p>
 * Supports MB1000 (EZ0), MB1010 (EZ1), MB1020 (EZ2), MB1030 (EZ3), MB1040 (EZ4).
 * </p>
 * <p>
 * <a href="https://www.maxbotix.com/documents/LV-MaxSonar-EZ_Datasheet.pdf">Datasheet</a>
 * </p>
 *
 * <h2>Specifications:</h2>
 * <ul>
 *   <li>Supply Voltage: 2.5V to 5.5V</li>
 *   <li>Current Draw: 2mA typical</li>
 *   <li>Detection Range: 0 to 254 inches (645.16 cm)</li>
 *   <li>Ranging: 6 to 254 inches (15.24 to 645.16 cm) with 1-inch resolution</li>
 *   <li>Objects closer than 6 inches typically report as 6 inches</li>
 *   <li>Reading Rate: Up to 20Hz (every 50ms)</li>
 *   <li>Operating Frequency: 42kHz</li>
 *   <li>Pulse Width Scale: 147µs per inch (57.87µs per cm)</li>
 * </ul>
 *
 * <h2>Pin Connections for Pulse Width Mode:</h2>
 * <ul>
 *   <li>Pin 2 (PW): Pulse width output - connect to GPIO input</li>
 *   <li>Pin 4 (RX): Optional trigger input - connect to GPIO output, or leave
 *       unconnected for free-run mode</li>
 *   <li>Pin 6 (+5V): Power supply 2.5V-5.5V</li>
 *   <li>Pin 7 (GND): Ground</li>
 * </ul>
 *
 * <h2>Sensor Variants:</h2>
 * <ul>
 *   <li>MB1000 (EZ0): Widest beam, highest sensitivity, best for people detection</li>
 *   <li>MB1010 (EZ1): Best balance of sensitivity and noise rejection</li>
 *   <li>MB1020 (EZ2): Good compromise between sensitivity and side object rejection</li>
 *   <li>MB1030 (EZ3): Narrow beam with good side object rejection</li>
 *   <li>MB1040 (EZ4): Narrowest beam, best side object rejection, best for
 *       large objects</li>
 * </ul>
 */
public class MaxBotixMaxSonarEZ implements DistanceSensorInterface {

    /** Minimum reported distance in cm (6 inches) */
    public static final float MIN_DISTANCE_CM = 15.24f;
    /** Maximum reported distance in cm (254 inches) */
    public static final float MAX_DISTANCE_CM = 645.16f;

    /**
     * Conversion factor from pulse width in nanoseconds to distance in centimeters.
     * <p>
     * The sensor outputs 147µs per inch. Converting to cm:
     * 147µs/inch * 1inch/2.54cm = 57.874µs/cm = 57874ns/cm
     * Therefore: cm = ns / 57874
     * </p>
     */
    private static final double NS_PER_CM = 57_874.015748;

    /** Trigger pulse duration in nanoseconds (minimum 20µs, using 25µs for safety) */
    private static final int TRIGGER_PULSE_NS = 25_000;

    /** Power-up delay in milliseconds before sensor is ready */
    private static final int POWER_UP_DELAY_MS = 250;

    /** Calibration cycle time in milliseconds */
    private static final int CALIBRATION_CYCLE_MS = 49;

    /**
     * Timeout for pulse width reading in nanoseconds.
     * Max range is 254 inches = 37,338µs pulse width. Using 50ms for safety margin.
     */
    private static final long PULSE_TIMEOUT_NS = 50_000_000L;

    private final DigitalInputDevice pulseWidthInput;
    private final DigitalOutputDevice rxTrigger;
    private final boolean freeRunMode;

    /**
     * Create a new LV-MaxSonar-EZ sensor in free-run mode.
     * <p>
     * The sensor will continuously take readings. Connect the sensor's PW pin
     * (Pin 2) to the specified GPIO.
     * </p>
     *
     * @param pulseWidthGpio GPIO number for pulse width input (connected to Pin 2 - PW)
     * @throws RuntimeIOException if an I/O error occurs
     */
    public MaxBotixMaxSonarEZ(int pulseWidthGpio) throws RuntimeIOException {
        this(DeviceFactoryHelper.getNativeDeviceFactory(), pulseWidthGpio, -1);
    }

    /**
     * Create a new LV-MaxSonar-EZ sensor with optional triggered mode.
     * <p>
     * Connect the sensor's PW pin (Pin 2) to pulseWidthGpio.
     * Optionally connect RX pin (Pin 4) to rxTriggerGpio for triggered operation,
     * or pass -1 for free-run mode.
     * </p>
     *
     * @param pulseWidthGpio GPIO number for pulse width input (connected to Pin 2 - PW)
     * @param rxTriggerGpio GPIO number for trigger output (connected to Pin 4 - RX),
     *                      or -1 for free-run mode
     * @throws RuntimeIOException if an I/O error occurs
     */
    public MaxBotixMaxSonarEZ(int pulseWidthGpio, int rxTriggerGpio)
            throws RuntimeIOException {
        this(DeviceFactoryHelper.getNativeDeviceFactory(), pulseWidthGpio, rxTriggerGpio);
    }

    /**
     * Create a new LV-MaxSonar-EZ sensor with a specific device factory.
     *
     * @param deviceFactory the device factory to use
     * @param pulseWidthGpio GPIO number for pulse width input (connected to Pin 2 - PW)
     * @param rxTriggerGpio GPIO number for trigger output (connected to Pin 4 - RX),
     *                      or -1 for free-run mode
     * @throws RuntimeIOException if an I/O error occurs
     */
    public MaxBotixMaxSonarEZ(GpioDeviceFactoryInterface deviceFactory,
                                int pulseWidthGpio, int rxTriggerGpio) throws RuntimeIOException {

        pulseWidthInput = new DigitalInputDevice(deviceFactory, pulseWidthGpio,
                GpioPullUpDown.NONE, GpioEventTrigger.BOTH);

        if (rxTriggerGpio >= 0) {
            rxTrigger = new DigitalOutputDevice(deviceFactory, rxTriggerGpio, true, false);
            freeRunMode = false;
        } else {
            rxTrigger = null;
            freeRunMode = true;
        }

        // Wait for power-up and first calibration cycle
        SleepUtil.sleepMillis(POWER_UP_DELAY_MS + CALIBRATION_CYCLE_MS);
    }

    /**
     * Trigger a single range reading.
     * <p>
     * Only applicable when using triggered mode (RX pin connected).
     * In free-run mode, this method does nothing.
     * </p>
     */
    public void triggerReading() {
        if (rxTrigger != null) {
            rxTrigger.setValue(true);
            SleepUtil.busySleep(TRIGGER_PULSE_NS);
            rxTrigger.setValue(false);
        }
    }

    /**
     * Force a recalibration of the sensor.
     * <p>
     * The sensor calibrates its ringdown pattern on power-up. If temperature,
     * humidity, or voltage changes significantly, recalibration may improve
     * close-range accuracy.
     * </p>
     * <p>
     * <strong>Important:</strong> Ensure no objects are within 36 cm (14 inches)
     * ideally, or at least 18 cm (7 inches) during calibration for best results.
     * </p>
     * <p>
     * Only works in triggered mode. In free-run mode, cycle power to recalibrate.
     * </p>
     */
    public void recalibrate() {
        if (rxTrigger != null) {
            // Hold RX low to stop ranging
            rxTrigger.setValue(false);
            SleepUtil.sleepMillis(100);
            // Trigger a new calibration cycle
            triggerReading();
            // Wait for calibration and first reading to complete
            SleepUtil.sleepMillis(CALIBRATION_CYCLE_MS * 2);
        }
    }

    /**
     * Get the distance reading in centimeters.
     * <p>
     * The sensor measures pulse width at 147µs per inch (57.87µs per cm).
     * Valid range is approximately 15.24 cm to 645.16 cm.
     * Objects closer than 15.24 cm (6 inches) typically report as 15.24 cm.
     * </p>
     *
     * @return distance in centimeters, or -1 if reading failed
     * @throws RuntimeIOException if an I/O error occurs
     */
    @Override
    public float getDistanceCm() throws RuntimeIOException {
        if (!freeRunMode) {
            triggerReading();
        }

        long startTime = System.nanoTime();

        // Wait for pulse to go high
        while (!pulseWidthInput.getValue()) {
            if (System.nanoTime() - startTime > PULSE_TIMEOUT_NS) {
                Logger.warn("Timeout waiting for pulse to go high");
                return -1;
            }
        }
        long pulseStart = System.nanoTime();

        // Wait for pulse to go low
        while (pulseWidthInput.getValue()) {
            if (System.nanoTime() - pulseStart > PULSE_TIMEOUT_NS) {
                Logger.warn("Timeout waiting for pulse to go low");
                return -1;
            }
        }
        long pulseEnd = System.nanoTime();

        // Calculate distance in cm directly from nanoseconds
        // Using double for intermediate calculation to maintain precision
        double distanceCm = (pulseEnd - pulseStart) / NS_PER_CM;

        // Clamp to valid range
        if (distanceCm < MIN_DISTANCE_CM) {
            return MIN_DISTANCE_CM;
        } else if (distanceCm > MAX_DISTANCE_CM) {
            return MAX_DISTANCE_CM;
        }

        return (float) distanceCm;
    }

    /**
     * Check if the sensor is in free-run mode.
     *
     * @return true if free-run mode (no trigger pin), false if triggered mode
     */
    public boolean isFreeRunMode() {
        return freeRunMode;
    }

    @Override
    public void close() {
        Logger.trace("close()");

        if (pulseWidthInput != null) {
            pulseWidthInput.close();
        }
        if (rxTrigger != null) {
            rxTrigger.close();
        }
    }
}
