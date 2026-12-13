package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

/**
 * Velocity Flywheel Controller utilizing FTC internal hardware PIDF control (DcMotorEx.setVelocity).
 */
public class FlyWheel {

    /**
     * Enumeration representing FlyWheel control mode (MANUAL open-loop vs PID closed-loop velocity).
     */
    public enum ControlMode {
        MANUAL,
        PID
    }

    public enum FlyWheelNum {
        ONE,
        TWO
    }

    // --- DEBUGGING ---
    public boolean isDebugEnabled = false;
    private UdpClientPlot plotClient;
    private String plotClientHost = "192.168.43.100";
    private int plotClientPort = 7778;

    // --- Constants ---
    public static double TICKS_PER_REVOLUTION = 28.0; // Shooter motors

    // Default internal PIDF Coefficients for Flywheels
    private static final double DEFAULT_KP = 20.0;
    private static final double DEFAULT_KI = 3.0;
    private static final double DEFAULT_KD = 10.0;
    private static final double DEFAULT_KF = 1.1;

    // PIDF Coefficients cache
    private double kP, kI, kD, kF;

    // --- Hardware ---
    private final DcMotorEx motor;

    // --- Control State ---
    private ControlMode controlMode = ControlMode.PID;
    private double targetRPM = 0.0;
    private double targetTicksPerSecond = 0.0;
    private final ElapsedTime pidTimer = new ElapsedTime();
    private FlyWheelNum flyWheelNumber;

    /**
     * Main constructor for the FlyWheel class.
     */
    public FlyWheel(DcMotorEx motor, FlyWheelNum num) {
        this(motor, DEFAULT_KP, DEFAULT_KI, DEFAULT_KD, DEFAULT_KF, num);
    }

    /**
     * Constructor with specified PIDF coefficients.
     */
    public FlyWheel(DcMotorEx motor, double kP, double kI, double kD, double kF, FlyWheelNum number) {
        this.motor = motor;
        this.flyWheelNumber = number;

        if (this.motor != null) {
            this.motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            this.motor.setDirection((number == FlyWheelNum.ONE) ? DcMotorSimple.Direction.FORWARD : DcMotorSimple.Direction.REVERSE);
            this.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            setPIDFCoefficients(kP, kI, kD, kF);
        }

        pidTimer.reset();
    }

    // --- CONTROL MODE CONTROL ---

    public void setControlMode(ControlMode mode) {
        if (this.controlMode != mode) {
            this.controlMode = mode;
            if (motor != null) {
                if (mode == ControlMode.PID) {
                    motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                } else {
                    motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    motor.setPower(0);
                }
            }
        }
    }

    public ControlMode getControlMode() {
        return controlMode;
    }

    /**
     * Enables or disables the UDP plot client for debugging.
     */
    public void setDebug(boolean enable) {
        if (enable && !this.isDebugEnabled) {
            this.isDebugEnabled = true;
            if (plotClient == null) {
                plotClient = new UdpClientPlot(plotClientHost, plotClientPort);
                if (plotClient.isInitialized()) {
                    long initTime = System.currentTimeMillis();
                    plotClient.sendYLimits(initTime, 6500, 0);
                    plotClient.sendYUnits(initTime + 1, "RPMs");
                    plotClient.sendYLimits2(initTime + 2, 10.0, 0.0);
                    plotClient.sendYUnits2(initTime + 3, "Amps");

                    if (flyWheelNumber == FlyWheelNum.ONE) {
                        plotClient.sendSeriesNameLine(initTime + 4, "Target RPM ONE", 1);
                        plotClient.sendSeriesNameLine(initTime + 5, "Current RPM ONE", 2);
                    } else {
                        plotClient.sendSeriesNameLine(initTime + 4, "Target RPM TWO", 3);
                        plotClient.sendSeriesNameLine(initTime + 5, "Current RPM TWO", 4);
                    }

                    plotClient.sendKeyValue(initTime + 6, "TICKS_PER_REV" + flyWheelNumber, String.format(Locale.US, "%.2f", TICKS_PER_REVOLUTION));
                    plotClient.sendTextMarker(initTime + 7, "FlyWheel Debug Enabled", "top");
                }
            }
        } else if (!enable && this.isDebugEnabled) {
            this.isDebugEnabled = false;
            close();
        }
    }

    /**
     * Sets the internal hardware velocity PIDF coefficients for the flywheel motor.
     */
    public void setPIDFCoefficients(double kP, double kI, double kD, double kF) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;

        if (motor != null) {
            motor.setVelocityPIDFCoefficients(kP, kI, kD, kF);
        }

        if (isDebugEnabled && plotClient != null) {
            long time = System.currentTimeMillis();
            plotClient.sendKeyValue(time, "PID_P" + flyWheelNumber, String.format(Locale.US, "%.5f", this.kP));
            plotClient.sendKeyValue(time, "PID_I" + flyWheelNumber, String.format(Locale.US, "%.5f", this.kI));
            plotClient.sendKeyValue(time, "PID_D" + flyWheelNumber, String.format(Locale.US, "%.5f", this.kD));
            plotClient.sendKeyValue(time, "PID_F" + flyWheelNumber, String.format(Locale.US, "%.5f", this.kF));
        }
    }

    public void incrementP(double increment) { setPIDFCoefficients(getkP() + increment, getkI(), getkD(), getkF()); }
    public void incrementI(double increment) { setPIDFCoefficients(getkP(), getkI() + increment, getkD(), getkF()); }
    public void incrementD(double increment) { setPIDFCoefficients(getkP(), getkI(), getkD() + increment, getkF()); }
    public void incrementF(double increment) { setPIDFCoefficients(getkP(), getkI(), getkD(), getkF() + increment); }

    public void incrementRPM(double increment) { setRPM(targetRPM + increment); }

    public double getkP() {
        if (motor != null) {
            PIDFCoefficients c = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            if (c != null) return c.p;
        }
        return kP;
    }

    public double getkI() {
        if (motor != null) {
            PIDFCoefficients c = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            if (c != null) return c.i;
        }
        return kI;
    }

    public double getkD() {
        if (motor != null) {
            PIDFCoefficients c = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            if (c != null) return c.d;
        }
        return kD;
    }

    public double getkF() {
        if (motor != null) {
            PIDFCoefficients c = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            if (c != null) return c.f;
        }
        return kF;
    }

    public void reset() {
        pidTimer.reset();
    }

    public void setRPM(double rpm) {
        this.targetRPM = rpm;
        this.targetTicksPerSecond = (targetRPM * TICKS_PER_REVOLUTION) / 60.0;
        if (rpm == 0) {
            if (motor != null) motor.setPower(0);
        } else {
            setControlMode(ControlMode.PID);
        }
    }

    public void setPower(double power) {
        setControlMode(ControlMode.MANUAL);
        if (motor != null) {
            motor.setPower(power);
        }
    }

    public double getTargetRPM() {
        return this.targetRPM;
    }

    public double getCurrentRPM() {
        if (motor == null) return 0.0;
        double currentTicksPerSecond = motor.getVelocity();
        return (currentTicksPerSecond * 60.0) / TICKS_PER_REVOLUTION;
    }

    /**
     * Updates the flywheel motor using internal hardware PIDF velocity control when in PID mode.
     */
    public void update() {
        if (motor == null) return;

        if (controlMode == ControlMode.PID) {
            if (targetRPM == 0) {
                if (motor.getPower() != 0) {
                    motor.setPower(0);
                }
            } else {
                targetTicksPerSecond = (targetRPM * TICKS_PER_REVOLUTION) / 60.0;
                motor.setVelocity(targetTicksPerSecond);
            }
        }

        if (isDebugEnabled && plotClient != null) {
            long time = System.currentTimeMillis();
            if (flyWheelNumber == FlyWheelNum.ONE) {
                plotClient.sendLineY(time, targetRPM, 1);
                plotClient.sendLineY(time, getCurrentRPM(), 2);
            } else {
                plotClient.sendLineY(time, targetRPM, 3);
                plotClient.sendLineY(time, getCurrentRPM(), 4);
            }

            plotClient.sendKeyValue(time, "motorPower" + flyWheelNumber, String.format(Locale.US, "%.3f", motor.getPower()));
            plotClient.sendKeyValue(time, "targetRPM" + flyWheelNumber, String.format(Locale.US, "%.0f", targetRPM));
            plotClient.sendKeyValue(time, "currentRPM" + flyWheelNumber, String.format(Locale.US, "%.0f", getCurrentRPM()));
        }
    }

    /**
     * Stops the flywheel motor.
     */
    public void stop() {
        setRPM(0);
        if (motor != null) motor.setPower(0);

        if (isDebugEnabled && plotClient != null) {
            long time = System.currentTimeMillis();
            plotClient.sendTextMarker(time, "FlyWheel Stopped", "mid");
            if (flyWheelNumber == FlyWheelNum.ONE) {
                plotClient.sendLineY(time, 0, 1);
                plotClient.sendLineY(time, 0, 2);
            } else {
                plotClient.sendLineY(time, 0, 3);
                plotClient.sendLineY(time, 0, 4);
            }
            plotClient.sendKeyValue(time, "motorPower" + flyWheelNumber, "0.00");
        }
    }

    public boolean isDebugEnabled() {
        return isDebugEnabled;
    }

    public void close() {
        if (plotClient != null) {
            plotClient.close();
            plotClient = null;
        }
        this.isDebugEnabled = false;
    }
}
