package org.firstinspires.ftc.teamcode.util;

/**
 * Ignores changes too small to matter, so motors and servos are not sent a new command on every loop.
 * Always pass the result to setPower() or setPosition(): the SDK skips repeated values by itself,
 * and still resends them every 500 ms.
 * Stopping, starting and changing direction are never ignored.
 */
public class SmallChangeFilter {

    private final double minChange;
    private double lastValue = Double.NaN; // Nothing sent yet

    /**
     * @param minChange Changes smaller than this are ignored.
     */
    public SmallChangeFilter(double minChange) {
        this.minChange = minChange;
    }

    /**
     * @param value The value we would like to send.
     * @return The value to send: the previous one if the change is too small, otherwise the new one.
     */
    public double apply(double value) {
        boolean sameDirection = Math.signum(value) == Math.signum(lastValue);
        if (!sameDirection || Math.abs(value - lastValue) >= minChange) {
            lastValue = value;
        }
        return lastValue;
    }
}
