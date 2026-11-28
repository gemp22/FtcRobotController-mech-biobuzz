package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.util.PIDController;

/**
 * The Turret subsystem manages rotary positioning of the turret using a CRServo
 * and an encoder with PID/PIDF control.
 */
public class Turret {

    private final CRServo turretServo;
    private final DcMotorEx turretEncoder;

    private final PIDController pidController = new PIDController(0.003, 0.0001, 0.0001, 0.0);

    private int targetPosition = 0;
    private int encoderOffset = 0;
    private boolean isManualMode = true;
    private double manualPower = 0.0;
    private boolean isServoInverted = false;
    private boolean isEncoderInverted = false;

    private double minPower = 0.08;   // static friction / deadband compensation
    private int tolerance = 3;        // ticks



    public Turret(RobotHardware robot) {
        this.turretServo = robot.turretServo;
        this.turretEncoder = robot.turretEncoder;

        if (this.turretEncoder != null) {
            this.turretEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            this.encoderOffset = this.turretEncoder.getCurrentPosition();
        }

        pidController.setOutputBounds(-1.0, 1.0);
        pidController.setTolerance(tolerance);
    }

    public void setTargetPosition(int target) {
        isManualMode = false;
        this.targetPosition = target;
        this.pidController.setTarget(target);
        this.pidController.reset();
    }

    public int getTargetPosition() {
        return targetPosition;
    }

    public boolean isManualMode() {
        return isManualMode;
    }

    public void setPower(double power) {
        if (Math.abs(power) > 0.05) {
            isManualMode = true;
            manualPower = Range.clip(power, -1.0, 1.0);
        } else if (isManualMode) {
            holdPosition();
        }
    }

    public void holdPosition() {
        int currentPos = getTurretPosition();
        this.targetPosition = currentPos;
        this.isManualMode = false;
        this.manualPower = 0.0;
        this.pidController.setTarget(this.targetPosition);
    }

    public int getRawEncoderPosition() {
        return (turretEncoder != null) ? turretEncoder.getCurrentPosition() : 0;
    }

    public int getTurretPosition() {
        if (turretEncoder != null) {
            int delta = turretEncoder.getCurrentPosition() - encoderOffset;
            return isEncoderInverted ? -delta : delta;
        }
        return 0;
    }

    public void resetEncoders() {
        if (turretEncoder != null) {
            encoderOffset = turretEncoder.getCurrentPosition();
        }
        pidController.reset();
    }

    public void update() {
        int currentPos = getTurretPosition();

        if (isManualMode) {
            if (turretServo != null) turretServo.setPower(manualPower);
            return;
        }

        int error = targetPosition - currentPos;
        double output = 0.0;

        if (Math.abs(error) > tolerance) {
            output = pidController.calculate(currentPos, targetPosition);
            // Make sure the output is big enough to actually move the servo
            if (Math.abs(output) < minPower) {
                output = Math.copySign(minPower, error);
            }
        } else {
            pidController.calculate(currentPos, targetPosition); // keep controller state updating
        }

        if (turretServo != null) turretServo.setPower(Range.clip(output, -1.0, 1.0));
    }

    public void stop() {
        manualPower = 0.0;
        if (turretServo != null) {
            turretServo.setPower(0);
        }
    }

    public PIDController getPidController() {
        return pidController;
    }

    public void setPIDFCoefficients(double kP, double kI, double kD, double kF) {
        pidController.setPIDF(kP, kI, kD, kF);
    }

    public void incrementP(double delta) { pidController.setP(pidController.getP() + delta); }
    public void incrementI(double delta) { pidController.setI(pidController.getI() + delta); }
    public void incrementD(double delta) { pidController.setD(pidController.getD() + delta); }
    public void incrementF(double delta) { pidController.setF(pidController.getF() + delta); }

    public double getkP() { return pidController.getP(); }
    public double getkI() { return pidController.getI(); }
    public double getkD() { return pidController.getD(); }
    public double getkF() { return pidController.getF(); }

    public void setServoInverted(boolean inverted) {
        this.isEncoderInverted = inverted;
        holdPosition();
        pidController.reset();
    }

    public void setManualPower(double power) {
        isManualMode = true;
        manualPower = Range.clip(power, -1.0, 1.0);
    }


    public double getManualPower() { return manualPower; }

    public double getMinPower() { return minPower; }
    public void setMinPower(double p) { minPower = Range.clip(p, 0.0, 1.0); }
    public void incrementMinPower(double delta) { setMinPower(minPower + delta); }

    public int getTolerance() { return tolerance; }
    public void setTolerance(int ticks) {
        tolerance = Math.max(0, ticks);
        pidController.setTolerance(tolerance);
    }

    public boolean isServoInverted() {
        return isServoInverted;
    }

    public void setEncoderInverted(boolean inverted) {
        this.isEncoderInverted = inverted;
    }

    public boolean isEncoderInverted() {
        return isEncoderInverted;
    }

    public boolean atTarget() {
        return Math.abs(targetPosition - getTurretPosition()) <= tolerance;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addLine("\n=== TURRET SERVO DIAGNOSTICS ===");
        telemetry.addData("Turret Servo Status", turretServo != null ? "CONNECTED" : "NOT FOUND");
        telemetry.addData("Turret Encoder Status", turretEncoder != null ? "FOUND (" + turretEncoder.getDeviceName() + ")" : "NOT FOUND");
        telemetry.addData("Turret Raw Encoder", getRawEncoderPosition());
        telemetry.addData("Turret Calculated Pos", getTurretPosition());
        telemetry.addData("Turret Target Pos", targetPosition);
        telemetry.addData("Turret PIDF", "P: %.5f | I: %.5f | D: %.5f | F: %.5f",
                pidController.getP(), pidController.getI(), pidController.getD(), pidController.getF());
        telemetry.addData("Turret PID Error", "%.1f", pidController.getLastError());
        telemetry.addData("Turret Servo Power", turretServo != null ? turretServo.getPower() : 0.0);
        telemetry.addData("Turret Min Power / Tol", "%.3f / %d ticks", minPower, tolerance);
    }
}
