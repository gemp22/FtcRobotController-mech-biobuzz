package org.firstinspires.ftc.teamcode.util.pid;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Rotational PIDF Controller modeled after FlyWheel's PID loop.
 *
 * Features:
 * - Direction-dependent (asymmetric) power clipping matching FlyWheel:
 *     If target >= 0: clip power between [minPositivePower, maxPositivePower]
 *     If target < 0:  clip power between [-maxNegativePower, -minNegativePower]
 * - FlyWheel method compatibility (setPIDFCoefficients, incrementP/I/D/F, getkP/I/D/F).
 * - Zero-crossing integral reset for fast settling.
 * - Anti-windup integral clamping.
 * - Continuous input angle wrapping option (e.g., -180° to +180° or 0° to 360°).
 * - Optional DcMotorEx hardware binding for direct update() & motor.setPower().
 */
public class RotationalPIDController {

    // --- PIDF Coefficients ---
    private double kP;
    private double kI;
    private double kD;
    private double kF;

    // --- Hardware (Optional) ---
    private DcMotorEx motor;

    // --- Control State ---
    private double target = 0.0;
    private double lastError = 0.0;
    private double integralSum = 0.0;
    private double tolerance = 1.0;

    private double lastMotorPowerBeforeClip = 0.0;
    private double lastMotorPower = 0.0;

    // --- Directional Power Clipping Bounds ---
    private double maxPositivePower = 1.0;
    private double minPositivePower = 0.0;
    private double maxNegativePower = 1.0;
    private double minNegativePower = 0.0;

    // --- Integral Clamping Bounds ---
    private double maxIntegralSum = 250.0;
    private double integralResetThreshold = 50.0;

    // --- Continuous Input (Angle Wrapping) ---
    private boolean isContinuous = true;
    private double minInput = -180.0;
    private double maxInput = 180.0;

    // --- Timer ---
    private final ElapsedTime pidTimer = new ElapsedTime();

    /**
     * Main constructor for standalone rotational PID controller.
     */
    public RotationalPIDController() {
        this(0.0, 0.0, 0.0, 0.0);
    }

    /**
     * Constructor with PID gains.
     */
    public RotationalPIDController(double kP, double kI, double kD) {
        this(kP, kI, kD, 0.0);
    }

    /**
     * Constructor with PIDF gains.
     */
    public RotationalPIDController(double kP, double kI, double kD, double kF) {
        setPIDFCoefficients(kP, kI, kD, kF);
        pidTimer.reset();
    }

    /**
     * Constructor with motor hardware binding.
     */
    public RotationalPIDController(DcMotorEx motor, double kP, double kI, double kD, double kF) {
        this.motor = motor;
        setPIDFCoefficients(kP, kI, kD, kF);
        pidTimer.reset();
    }

    // --- PIDF COEFFICIENTS (FLYWHEEL API STYLE) ---

    public void setPIDFCoefficients(double kP, double kI, double kD, double kF) {
        boolean changed = false;
        if (Math.abs(this.kP - kP) > 1e-9) { this.kP = kP; changed = true; }
        if (Math.abs(this.kI - kI) > 1e-9) { this.kI = kI; changed = true; }
        if (Math.abs(this.kD - kD) > 1e-9) { this.kD = kD; changed = true; }
        if (Math.abs(this.kF - kF) > 1e-9) { this.kF = kF; changed = true; }

        if (changed) {
            reset();
        }
    }

    public void setPID(double kP, double kI, double kD) {
        setPIDFCoefficients(kP, kI, kD, this.kF);
    }

    public void incrementP(double increment) { setPIDFCoefficients(kP + increment, kI, kD, kF); }
    public void incrementI(double increment) { setPIDFCoefficients(kP, kI + increment, kD, kF); }
    public void incrementD(double increment) { setPIDFCoefficients(kP, kI, kD + increment, kF); }
    public void incrementF(double increment) { setPIDFCoefficients(kP, kI, kD, kF + increment); }

    public double getkP() { return kP; }
    public double getkI() { return kI; }
    public double getkD() { return kD; }
    public double getkF() { return kF; }

    // --- ASYMMETRIC POWER LIMITS ---

    /**
     * Sets independent power limits for positive vs negative directional output.
     * @param maxNegative Upper magnitude for negative output (clipped to [-maxNegative, -minNegative]).
     * @param maxPositive Upper magnitude for positive output (clipped to [minPositive, maxPositive]).
     */
    public void setAsymmetricPowerLimits(double maxNegative, double maxPositive) {
        this.maxNegativePower = Math.abs(maxNegative);
        this.maxPositivePower = Math.abs(maxPositive);
    }

    public void setMaxPositivePower(double maxPositive) { this.maxPositivePower = Math.abs(maxPositive); }
    public double getMaxPositivePower() { return maxPositivePower; }

    public void setMaxNegativePower(double maxNegative) { this.maxNegativePower = Math.abs(maxNegative); }
    public double getMaxNegativePower() { return maxNegativePower; }

    public void setMinPositivePower(double minPositive) { this.minPositivePower = Math.abs(minPositive); }
    public double getMinPositivePower() { return minPositivePower; }

    public void setMinNegativePower(double minNegative) { this.minNegativePower = Math.abs(minNegative); }
    public double getMinNegativePower() { return minNegativePower; }

    // --- TARGET & CONTROL STATE ---

    public void setTarget(double target) {
        if (Math.abs(target - this.target) > integralResetThreshold) {
            reset();
        }
        this.target = target;
    }

    public double getTarget() {
        return target;
    }

    public void setTolerance(double tolerance) {
        this.tolerance = Math.abs(tolerance);
    }

    public double getTolerance() {
        return tolerance;
    }

    public void setContinuous(boolean continuous, double minInput, double maxInput) {
        this.isContinuous = continuous;
        this.minInput = minInput;
        this.maxInput = maxInput;
    }

    public boolean isContinuous() {
        return isContinuous;
    }

    public void reset() {
        integralSum = 0.0;
        lastError = 0.0;
        pidTimer.reset();
    }

    // --- CALCULATION & UPDATE LOOP (MATCHING FLYWHEEL PID) ---

    /**
     * Calculates control output based on current measured position/angle and set target.
     * Power is clipped depending on whether the target direction is positive or negative.
     *
     * @param current Current measured value (e.g. angle in degrees or velocity).
     * @param target Target setpoint value.
     * @return Directionally clipped motor power.
     */
    public double calculate(double current, double target) {
        this.target = target;
        return calculate(current);
    }

    /**
     * Calculates control output based on current measured position/angle against active target.
     */
    public double calculate(double current) {
        double error = target - current;

        // Continuous input angle wrapping (if enabled)
        if (isContinuous) {
            double inputRange = maxInput - minInput;
            while (error > inputRange / 2.0) error -= inputRange;
            while (error < -inputRange / 2.0) error += inputRange;
        }

        double deltaTime = pidTimer.seconds();
        pidTimer.reset();

        if (deltaTime <= 0.0 || deltaTime > 1.0) {
            deltaTime = 0.001;
        }

        // Reset integral sum when error crosses zero (prevents unwinding delay)
        if (Math.signum(error) != Math.signum(lastError) && lastError != 0) {
            integralSum = 0.0;
        }

        double p = kP * error;

        integralSum += error * deltaTime;
        if (kI != 0.0) {
            integralSum = Range.clip(integralSum, -maxIntegralSum / kI, maxIntegralSum / kI);
        }
        double i = kI * integralSum;

        double derivative = (deltaTime > 0) ? (error - lastError) / deltaTime : 0.0;
        double d = kD * derivative;
        lastError = error;

        double motorPower = p + i + d + kF;
        this.lastMotorPowerBeforeClip = motorPower;

        // FlyWheel-style direction-dependent power clipping:
        // If target >= 0: clip between [minPositivePower, maxPositivePower]
        // If target < 0:  clip between [-maxNegativePower, -minNegativePower]
        double minBound = (target >= 0.0) ? minPositivePower : -maxNegativePower;
        double maxBound = (target >= 0.0) ? maxPositivePower : -minNegativePower;

        motorPower = Range.clip(motorPower, minBound, maxBound);
        this.lastMotorPower = motorPower;

        return motorPower;
    }

    /**
     * Updates motor output using current measured value (if motor is bound).
     */
    public void update(double current) {
        double power = calculate(current);
        if (motor != null) {
            motor.setPower(power);
        }
    }

    public void stop() {
        setTarget(0.0);
        reset();
        if (motor != null) {
            motor.setPower(0.0);
        }
    }

    public boolean atTarget() {
        return Math.abs(lastError) <= tolerance;
    }

    public double getLastError() {
        return lastError;
    }

    public double getLastMotorPowerBeforeClip() {
        return lastMotorPowerBeforeClip;
    }

    public double getLastMotorPower() {
        return lastMotorPower;
    }

    // --- Unified methods for Turret compatibility ---
    public void setPIDF(double kP, double kI, double kD, double kF) {
        setPIDFCoefficients(kP, kI, kD, kF);
    }

    public void setP(double p) {
        setPIDFCoefficients(p, getkI(), getkD(), getkF());
    }

    public void setI(double i) {
        setPIDFCoefficients(getkP(), i, getkD(), getkF());
    }

    public void setD(double d) {
        setPIDFCoefficients(getkP(), getkI(), d, getkF());
    }

    public void setF(double f) {
        setPIDFCoefficients(getkP(), getkI(), getkD(), f);
    }

    public double getP() {
        return getkP();
    }

    public double getI() {
        return getkI();
    }

    public double getD() {
        return getkD();
    }

    public double getF() {
        return getkF();
    }

    public void setOutputBounds(double minOutput, double maxOutput) {
        setAsymmetricPowerLimits(Math.abs(minOutput), Math.abs(maxOutput));
    }


}
