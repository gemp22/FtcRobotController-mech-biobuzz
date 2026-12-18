package org.firstinspires.ftc.teamcode.util.pid;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

public class NewPIDController {
    // --- Range / thresholds ---
    public double setPoint = 0, minInput = -180, maxInput = 180;
    public double minOutput = -1, maxOutput = 1, thresholdPercent = 1;

    // --- Gains ---
    private double Kp, Ki, Kd;

    // --- Settings ---
    private double integralLimit = 0.25;   // max contribution of Ki * integralSum
    private double taperDistance = 20.0;   // degrees from the limit where power tapers
    private double taperFloor = 0.2;       // minimum power scale inside the taper

    // --- State ---
    private boolean firstRun = true;
    private double currentError = 0;
    private double integralSum = 0;
    private double lastError = 0;

    private final ElapsedTime PIDtimer = new ElapsedTime();

    /**
     * @param Kp proportional gain (output per degree of error)
     * @param Ki integral gain (output per degree-second)
     * @param Kd derivative gain (output per deg/s of error change)
     */
    public NewPIDController(double Kp, double Ki, double Kd) {
        this.Kp = Kp;
        this.Ki = Ki;
        this.Kd = Kd;
    }

    // ---------------- Configuration ----------------

    /** @param thresholdPercent "at target" window as a percent of the input range (1 = 3.6 deg on 360) */
    public void setThresholdValuePID(double thresholdPercent) {
        this.thresholdPercent = thresholdPercent;
    }

    /**
     * @param minInput lowest allowed angle (e.g. -180)
     * @param maxInput highest allowed angle (e.g. 180)
     */
    public void setInputRangePID(double minInput, double maxInput) {
        this.minInput = minInput;
        this.maxInput = maxInput;
    }

    /**
     * @param minOutput lowest motor power (e.g. -0.3 while testing)
     * @param maxOutput highest motor power (e.g. 0.3 while testing)
     */
    public void setOutputRangePID(double minOutput, double maxOutput) {
        this.minOutput = minOutput;
        this.maxOutput = maxOutput;
    }

    /**
     * Sets all three gains at once and clears state. Use for live tuning.
     * @param Kp proportional gain
     * @param Ki integral gain
     * @param Kd derivative gain
     */
    public void setPID(double Kp, double Ki, double Kd) {
        this.Kp = Kp;
        this.Ki = Ki;
        this.Kd = Kd;
        reset();
    }

    /** @param limit max contribution of Ki * integralSum to the output */
    public void setIntegralLimit(double limit) {
        this.integralLimit = Math.abs(limit);
    }

    /**
     * @param distance degrees from the limit where power starts tapering
     * @param floor    minimum power scale (0 to 1) inside the taper
     */
    public void setTaper(double distance, double floor) {
        this.taperDistance = Math.max(distance, 1e-3);
        this.taperFloor = Range.clip(floor, 0, 1);
    }

    // ---------------- Setpoint ----------------

    /**
     * Sets the target. Clamps to the input range and resets I/D state on change.
     * @param sp target angle in degrees (+90 = left, -90 = right)
     */
    public void setSetPointPID(double sp) {
        sp = Range.clip(sp, minInput, maxInput);
        if (Math.abs(sp - this.setPoint) > 1e-4) {
            this.setPoint = sp;
            reset();
        }
    }

    // ---------------- Compute ----------------

    /**
     * @param input current turret angle in degrees, unwrapped (can read 183 or -183)
     * @return motor power within [minOutput, maxOutput]
     */
    public double getComputedOutputPID(double input) {
        double error = setPoint - input;   // signed, no wrapping
        currentError = error;

        double dt = PIDtimer.seconds();
        PIDtimer.reset();
        if (dt <= 0.0 || dt > 1.0) dt = 0.001;

        if (lastError != 0 && Math.signum(error) != Math.signum(lastError)) {
            integralSum = 0;
        }

        integralSum += error * dt;
        if (Ki != 0) {
            integralSum = Range.clip(integralSum, -integralLimit / Ki, integralLimit / Ki);
        }

        double derivative = firstRun ? 0 : (error - lastError) / dt;
        firstRun = false;
        lastError = error;

        double output = Kp * error + Ki * integralSum + Kd * derivative;

        // Don't push further past the limit
        if (input >= maxInput && output > 0) output = 0;
        if (input <= minInput && output < 0) output = 0;

        // Taper power near a limit when heading toward it
        double distToLimit = (output > 0) ? (maxInput - input) : (input - minInput);
        if (distToLimit < taperDistance && output != 0
                && Math.signum(output) == Math.signum(input)) {
            output *= Math.max(distToLimit / taperDistance, taperFloor);
        }

        return Range.clip(output, minOutput, maxOutput);
    }

    // ---------------- Status ----------------

    /** @return true if |error| is within thresholdPercent of the input range */
    public boolean hasPIDControllerReachedTarget() {
        double percentDiff = Math.abs(currentError) / (maxInput - minInput) * 100.0;
        return percentDiff < thresholdPercent;
    }

    /** Clears integral, last error, and timer. Call when enabling or after a big target jump. */
    public void reset() {
        integralSum = 0;
        lastError = 0;
        firstRun = true;
        PIDtimer.reset();
    }

    // ---------------- Getters (for telemetry) ----------------
    public double getKp() { return Kp; }
    public double getKi() { return Ki; }
    public double getKd() { return Kd; }
    public double getError() { return currentError; }
    public double getSetPoint() { return setPoint; }

    // --- Unified methods for Turret compatibility ---
    public void setTarget(double target) {
        setSetPointPID(target);
    }

    public double getTarget() {
        return getSetPoint();
    }

    public double calculate(double current, double target) {
        setSetPointPID(target);
        return getComputedOutputPID(current);
    }

    public double calculate(double current) {
        return getComputedOutputPID(current);
    }

    public void setPIDF(double kP, double kI, double kD, double kF) {
        setPID(kP, kI, kD);
    }

    public void setP(double p) {
        setPID(p, Ki, Kd);
    }

    public void setI(double i) {
        setPID(Kp, i, Kd);
    }

    public void setD(double d) {
        setPID(Kp, Ki, d);
    }

    public void setF(double f) {
        // Not used
    }

    public double getP() {
        return Kp;
    }

    public double getI() {
        return Ki;
    }

    public double getD() {
        return Kd;
    }

    public double getF() {
        return 0.0;
    }

    public void setOutputBounds(double minOutput, double maxOutput) {
        setOutputRangePID(minOutput, maxOutput);
    }

    public void setTolerance(double tolerance) {
        // stored or threshold
    }

    public double getTolerance() {
        return thresholdPercent;
    }

    public boolean atTarget() {
        return hasPIDControllerReachedTarget();
    }

    public double getLastError() {
        return currentError;
    }
}