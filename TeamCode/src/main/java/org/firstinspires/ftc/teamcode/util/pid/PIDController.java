package org.firstinspires.ftc.teamcode.util.pid;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * A general-purpose PIDF (Proportional, Integral, Derivative, Feedforward) Controller.
 * Supports position/velocity control for mechanisms such as lifts (FlowerWedge), turrets,
 * arms, and flywheels.
 *
 * Features:
 * - Proportional, Integral, Derivative, and Feedforward (PIDF) control calculations
 * - Anti-windup integral clamping and zero-crossing integral reset
 * - Continuous input wrapping for circular mechanisms (e.g., 360-degree turrets)
 * - Output clamping boundaries
 * - Settling tolerance evaluation
 */
public class PIDController {

    // --- PIDF Coefficients ---
    private double kP;
    private double kI;
    private double kD;
    private double kF;
    private double feedforwardDeadband = 0.0;

    // --- Control State ---
    private double target = 0.0;
    private double lastError = 0.0;
    private double integralSum = 0.0;
    private double tolerance = 5.0;

    // --- Output Clamping Bounds ---
    private double minOutput = -1.0;
    private double maxOutput = 1.0;

    // --- Integral Clamping Bounds ---
    private double maxIntegralSum = 1.0;

    // --- Continuous Input (Angle Wrapping for Turrets) ---
    private boolean isContinuous = false;
    private double minInput = 0.0;
    private double maxInput = 360.0;

    // --- Timer ---
    private final ElapsedTime timer = new ElapsedTime();

    /**
     * Constructor with zero default gains.
     */
    public PIDController() {
        this(0.0, 0.0, 0.0, 0.0);
    }

    /**
     * Constructor with P, I, D gains.
     */
    public PIDController(double kP, double kI, double kD) {
        this(kP, kI, kD, 0.0);
    }

    /**
     * Full Constructor with P, I, D, F gains.
     */
    public PIDController(double kP, double kI, double kD, double kF) {
        setPIDF(kP, kI, kD, kF);
        timer.reset();
    }

    public void setPIDF(double kP, double kI, double kD, double kF) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
        reset();
    }

    public void setPID(double kP, double kI, double kD) {
        setPIDF(kP, kI, kD, this.kF);
    }

    public void setP(double kP) { this.kP = kP; }
    public void setI(double kI) { this.kI = kI; reset(); }
    public void setD(double kD) { this.kD = kD; }
    public void setF(double kF) { this.kF = kF; }

    public double getP() { return kP; }
    public double getI() { return kI; }
    public double getD() { return kD; }
    public double getF() { return kF; }

    public void setFeedforwardDeadband(double deadband) { this.feedforwardDeadband = Math.abs(deadband); }
    public double getFeedforwardDeadband() { return feedforwardDeadband; }

    public void setTarget(double target) {
        if (Math.abs(target - this.target) > 1e-4) {
            this.target = target;
            reset();
        }
    }

    public double getTarget() {
        return target;
    }

    public void setOutputBounds(double minOutput, double maxOutput) {
        this.minOutput = minOutput;
        this.maxOutput = maxOutput;
    }

    public void setIntegralBounds(double maxIntegralSum) {
        this.maxIntegralSum = Math.abs(maxIntegralSum);
    }

    public void setTolerance(double tolerance) {
        this.tolerance = Math.abs(tolerance);
    }

    public double getTolerance() {
        return tolerance;
    }

    /**
     * Configures continuous input angle wrapping (useful for turrets).
     * Example for degree turrets: setContinuous(true, -180.0, 180.0) or (true, 0.0, 360.0).
     */
    public void setContinuous(boolean continuous, double minInput, double maxInput) {
        this.isContinuous = continuous;
        this.minInput = minInput;
        this.maxInput = maxInput;
    }

    public boolean isContinuous() {
        return isContinuous;
    }

    /**
     * Resets the internal state registers (integral sum, last error, timer).
     */
    public void reset() {
        this.integralSum = 0.0;
        this.lastError = 0.0;
        this.timer.reset();
//        System.out.printf(Locale.US, "ALEJANDRO PIDController REST");
    }

    /**
     * Calculates control output based on current measured position and active target.
     * @param current Measured position or angle.
     * @return Calculated control output (clamped within minOutput and maxOutput).
     */
    public double calculate(double current) {
        return calculate(current, this.target);
    }

    /**
     * Calculates control output based on current measured position and specified target.
     * @param current Measured position or angle.
     * @param target Target position or angle.
     * @return Calculated control output.
     */
    public double calculate(double current, double target) {
        this.target = target;
        double error = target - current;

        // Continuous input angle wrapping (for Turret)
        if (isContinuous) {
            double inputRange = maxInput - minInput;
            while (error > inputRange / 2.0) error -= inputRange;
            while (error < -inputRange / 2.0) error += inputRange;
        }

        double dt = timer.seconds();
        timer.reset();

        if (dt <= 0.0 || dt > 1.0) {
            dt = 0.001;
        }

        if (Math.signum(error) != Math.signum(lastError) && lastError != 0) {
            integralSum = 0.0;
        }

        integralSum += error * dt;
        if (kI != 0.0) {
            integralSum = Range.clip(integralSum, -maxIntegralSum / kI, maxIntegralSum / kI);
        }

        double derivative = (error - lastError) / dt;
        lastError = error;

        double p = kP * error;
        double i = kI * integralSum;
        double d = kD * derivative;
        double f = 0.0;
        if (Math.abs(error) > feedforwardDeadband) {
            f = kF * Math.signum(error);
        }

        double output = p + i + d + f;
//        System.out.printf(Locale.US, "ALEJANDRO output (before clip):%.3f p:%.3f i:%.3f d:%.3f f:%.3f err:%.3f target:%.3f current:%.3f %n",
//                output,
//                p,
//                i,d,f,error,target,current);

        return Range.clip(output, -1.0, 1.0);
    }

    /**
     * Evaluates if the current error is within specified tolerance bounds.
     */
    public boolean atTarget() {
        return Math.abs(lastError) <= tolerance;
    }

    public double getLastError() {
        return lastError;
    }
}
