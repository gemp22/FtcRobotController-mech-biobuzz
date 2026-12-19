package org.firstinspires.ftc.teamcode.util.pid;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

public class PIDFVController {
    // --- Range / thresholds ---
    public double setPoint = 0, minInput = -180, maxInput = 180;
    public double minOutput = -1, maxOutput = 1, thresholdPercent = 1;

    // --- Gains ---
    private double Kp = 0;
    private double Ki = 0;
    private double Kd = 0;
    private double Kf = 0;                 // static friction FF (constant push toward target)
    private double Kv = 0;                 // velocity FF (output per deg/s of setpoint motion)

    // --- Settings ---
    private double integralLimit = 0.25;   // max contribution of Ki * integralSum
    private double deadband = 1.0;         // degrees; kF is off inside this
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
     * @param Kf static friction feedforward (typically 0.03 to 0.10)
     * @param Kv velocity feedforward (roughly 1 / max turret speed in deg/s)
     */
    public PIDFVController(double Kp, double Ki, double Kd, double Kf, double Kv) {
        this.Kp = Kp;
        this.Ki = Ki;
        this.Kd = Kd;
        this.Kf = Kf;
        this.Kv = Kv;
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
     * Sets P, I, D at once and clears state. Use for live tuning.
     * @param Kp proportional gain
     * @param Ki integral gain
     * @param Kd derivative gain
     */
    public void setPIDFV(double Kp, double Ki, double Kd, double Kf, double Kv) {
        this.Kp = Kp;
        this.Ki = Ki;
        this.Kd = Kd;
        this.Kf = Kf;
        this.Kv = Kv;
        reset();
    }

    /** @param kF static friction feedforward */
    public void setF(double kF) { this.Kf = kF; }

    /** @param kV velocity feedforward (output per deg/s) */
    public void setV(double kV) { this.Kv = kV; }

    /** @param limit max contribution of Ki * integralSum to the output */
    public void setIntegralLimit(double limit) { this.integralLimit = Math.abs(limit); }

    /** @param deadband degrees of error inside which kF is turned off */
    public void setDeadband(double deadband) { this.deadband = Math.abs(deadband); }
    public double getDeadband() { return deadband; }

    /**
     * @param distance degrees from the limit where power starts tapering
     * @param floor    minimum power scale (0 to 1) inside the taper
     */
    public void setTaper(double distance, double floor) {
        this.taperDistance = Math.max(distance, 1e-3);
        this.taperFloor = Range.clip(floor, 0, 1);
    }

    // ---------------- Setpoints ----------------

    /**
     * Discrete target change. Clamps to the input range and resets I/D state.
     * @param sp target angle in degrees (+90 = left, -90 = right)
     */
    public void setSetPointPID(double sp) {
        sp = Range.clip(sp, minInput, maxInput);
        if (Math.abs(sp - this.setPoint) > 1e-4) {
            this.setPoint = sp;
            reset();
        }
    }

    /**
     * Continuous target update for tracking. Clamps but does NOT reset state.
     * If the target jumps a lot (say 30+ degrees), use setSetPointPID instead.
     * @param sp target angle in degrees
     */
    public void setTrackingSetPointPID(double sp) {
        this.setPoint = Range.clip(sp, minInput, maxInput);
    }

    // ---------------- Compute ----------------

    /**
     * Fixed-target output (no velocity feedforward).
     * @param input current turret angle in degrees, unwrapped (can read 183 or -183)
     * @return motor power within [minOutput, maxOutput]
     */
    public double getComputedOutputPID(double input) {
        return compute(input, 0.0);
    }

    /**
     * Tracking output with velocity feedforward.
     * @param input          current turret angle in degrees, unwrapped
     * @param targetVelocity how fast the setpoint is moving, in deg/s (+ = toward left)
     * @return motor power within [minOutput, maxOutput]
     */
    public double getComputedOutputPID(double input, double targetVelocity) {
        return compute(input, targetVelocity);
    }

    private double compute(double input, double targetVelocity) {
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

        // F: static friction push, off inside the deadband to avoid buzzing
        if (Math.abs(error) > deadband) {
            output += Kf * Math.signum(error);
        }

        // V: velocity feedforward for a moving setpoint
        output += Kv * targetVelocity;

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
    public double getKf() { return Kf; }
    public double getKv() { return Kv; }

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
        setPIDFV(kP, kI, kD, kF, Kv);
    }

    public void setP(double p) {
        setPIDFV(p, Ki, Kd, Kf, Kv);
    }

    public void setI(double i) {
        setPIDFV(Kp, i, Kd, Kf, Kv);
    }

    public void setD(double d) {
        setPIDFV(Kp, Ki, d, Kf, Kv);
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
        return Kf;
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