package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * IntakeRoller provides dual-motor open-loop power control for intake and feeder motors.
 */
public class IntakeRoller {
    // --- CONSTANTS ---
    public static double TICKS_PER_REVOLUTION = 28.0;
    public static double MAX_RPM = 6000.0;

    // --- STATE VARIABLES ---
    private double intakePower = 0.0;
    private double feederPower = 0.0;

    // --- DEBUGGING ---
    private boolean isDebugEnabled = false;
    private UdpClientPlot plotClient;
    private String plotClientHost = "192.168.43.100";
    private int plotClientPort = 7778;

    // --- HARDWARE ---
    private final DcMotorEx intakeMotor1;
    private final DcMotorEx intakeMotor2;

    public IntakeRoller(DcMotorEx motor1, DcMotorEx motor2) {
        this(motor1, motor2, 0, 0, 0, 0);
    }

    public IntakeRoller(DcMotorEx motor1, DcMotorEx motor2, double kP, double kI, double kD, double kF) {
        this.intakeMotor1 = motor1;
        this.intakeMotor2 = motor2;

        if (this.intakeMotor1 != null) {
            this.intakeMotor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            this.intakeMotor1.setDirection(DcMotor.Direction.FORWARD);
            this.intakeMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        if (this.intakeMotor2 != null) {
            this.intakeMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            this.intakeMotor2.setDirection(DcMotor.Direction.REVERSE);
            this.intakeMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
    }

    /**
     * Sets direct open-loop power for both motors.
     */
    public void setPower(double power) {
        setPowers(power, power);
    }

    /**
     * Sets direct open-loop power independently for intake motor (m1) and feeder motor (m2).
     */
    public void setPowers(double intakePower, double feederPower) {
        this.intakePower = Range.clip(intakePower, -1.0, 1.0);
        this.feederPower = Range.clip(feederPower, -1.0, 1.0);
    }

    public void setIntakePower(double power) {
        this.intakePower = Range.clip(power, -1.0, 1.0);
    }

    public void setFeederPower(double power) {
        this.feederPower = Range.clip(power, -1.0, 1.0);
    }

    /**
     * Legacy helper converting target RPM to open-loop motor power scale.
     */
    public void setRPM(double rpm) {
        setPower(rpm / MAX_RPM);
    }

    public void setRPMs(double intakeRpm, double feederRpm) {
        setPowers(intakeRpm / MAX_RPM, feederRpm / MAX_RPM);
    }

    public void setIntakeRPM(double rpm) {
        setIntakePower(rpm / MAX_RPM);
    }

    public void setFeederRPM(double rpm) {
        setFeederPower(rpm / MAX_RPM);
    }

    public double getCurrentRPM() {
        return getIntakeRPM();
    }

    public double getIntakeRPM() {
        if (intakeMotor1 == null) return 0.0;
        return (intakeMotor1.getVelocity() * 60.0) / TICKS_PER_REVOLUTION;
    }

    public double getFeederRPM() {
        if (intakeMotor2 == null) return 0.0;
        return (intakeMotor2.getVelocity() * 60.0) / TICKS_PER_REVOLUTION;
    }

    public double getTargetRPM() {
        return intakePower * MAX_RPM;
    }

    public double getTargetIntakeRPM() { return intakePower * MAX_RPM; }
    public double getTargetFeederRPM() { return feederPower * MAX_RPM; }

    public double getIntakePower() { return intakePower; }
    public double getFeederPower() { return feederPower; }

    // --- Legacy Stubs for Compatibility ---
    @Deprecated public void setPIDFCoefficients(double kP, double kI, double kD, double kF) {}
    @Deprecated public double getkP() { return 0; }
    @Deprecated public double getkI() { return 0; }
    @Deprecated public double getkD() { return 0; }
    @Deprecated public double getkF() { return 0; }
    @Deprecated public void adjustP(double delta) {}
    @Deprecated public void adjustI(double delta) {}
    @Deprecated public void adjustD(double delta) {}
    @Deprecated public void adjustF(double delta) {}
    @Deprecated public void reset() {}

    public void setDebug(boolean enable) {
        if (enable && !this.isDebugEnabled) {
            this.isDebugEnabled = true;
            if (plotClient == null) {
                plotClient = new UdpClientPlot(plotClientHost, plotClientPort);
            }
        } else if (!enable && this.isDebugEnabled) {
            this.isDebugEnabled = false;
            close();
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

    /**
     * Main control loop. Outputs power commands to both intake motors.
     */
    public void update() {
        if (intakeMotor1 != null) intakeMotor1.setPower(intakePower);
        if (intakeMotor2 != null) intakeMotor2.setPower(feederPower);

        if (isDebugEnabled && plotClient != null) {
            long time = System.currentTimeMillis();
            plotClient.sendLineY(time, getTargetRPM(), 1);
            plotClient.sendLineY(time, getIntakeRPM(), 2);
            if (intakeMotor1 != null) plotClient.sendLineY2(time, intakeMotor1.getCurrent(CurrentUnit.AMPS), 3);
            if (intakeMotor2 != null) plotClient.sendLineY2(time, intakeMotor2.getCurrent(CurrentUnit.AMPS), 4);
        }
    }

    /**
     * Stops both intake and feeder motors.
     */
    public void stop() {
        intakePower = 0.0;
        feederPower = 0.0;
        if (intakeMotor1 != null) intakeMotor1.setPower(0);
        if (intakeMotor2 != null) intakeMotor2.setPower(0);
    }
}
