package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Low-level hardware controller driver object for the linear lift assembly.
 * Powered by a continuous rotation servo (CRServo) with non-PID power actuation.
 * Supports localization via Encoder, Limit Switches, or Both simultaneously.
 */
public class FlowerWedge {

    /**
     * Enum specifying the active localization mode for tracking lift position.
     */
    public enum LocalizationMode {
        ENCODER,
        LIMIT_SWITCHES,
        BOTH
    }

    // --- Hardware Access Hooks ---
    private final CRServo liftServo;
    private DcMotorEx liftEncoder;
    private TouchSensor bottomLimitSwitch;
    private TouchSensor topLimitSwitch;

    // --- Localization Configuration ---
    private LocalizationMode localizationMode;

    // --- Hardcoded Structural Safety Limits (Ticks) ---
    public static final int MAX_HEIGHT = 2690;
    public static final int MIN_HEIGHT = 0;
    public static final int TOLERANCE = 25;
    private static final double LIFT_SPEED = 1.0;

    // --- State Registers ---
    private int targetPosition = 0;
    private boolean isManualMode = true;
    private double manualPower = 0.0;
    private int estimatedPosition = MIN_HEIGHT;
    private boolean isLimitBypassEnabled = false;
    private boolean isServoInverted = false;
    private boolean isEncoderInverted = false;
    private int encoderOffset = 0;

    /**
     * Full Constructor: Accepts single CRServo, optional encoder, and dual limit switches.
     */
    public FlowerWedge(CRServo liftServo, DcMotorEx liftEncoder, TouchSensor bottomLimitSwitch, TouchSensor topLimitSwitch) {
        this.liftServo = liftServo;
        this.liftEncoder = liftEncoder;
        this.bottomLimitSwitch = bottomLimitSwitch;
        this.topLimitSwitch = topLimitSwitch;

        if (liftEncoder != null && (bottomLimitSwitch != null || topLimitSwitch != null)) {
            this.localizationMode = LocalizationMode.BOTH;
        } else if (liftEncoder != null) {
            this.localizationMode = LocalizationMode.ENCODER;
        } else {
            this.localizationMode = LocalizationMode.LIMIT_SWITCHES;
        }

        initHardware();
    }

    /**
     * Constructor: Single CRServo with single bottom limit switch and optional encoder.
     */
    public FlowerWedge(CRServo liftServo, DcMotorEx liftEncoder, TouchSensor liftLimitSwitch) {
        this(liftServo, liftEncoder, liftLimitSwitch, null);
    }

    /**
     * Constructor: Single CRServo with limit switches only (no encoder).
     */
    public FlowerWedge(CRServo liftServo, TouchSensor bottomLimitSwitch, TouchSensor topLimitSwitch) {
        this(liftServo, null, bottomLimitSwitch, topLimitSwitch);
        this.localizationMode = LocalizationMode.LIMIT_SWITCHES;
    }

    /**
     * Constructor: Single CRServo with encoder only (no limit switches).
     */
    public FlowerWedge(CRServo liftServo, DcMotorEx liftEncoder) {
        this(liftServo, liftEncoder, null, null);
        this.localizationMode = LocalizationMode.ENCODER;
    }

    /**
     * Initializes hardware modes and zeros encoders if available.
     */
    private void initHardware() {
        if (liftEncoder != null) {
            liftEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            encoderOffset = liftEncoder.getCurrentPosition();
        }
        if (liftServo != null) {
            liftServo.setPower(0);
        }
    }

    public void setLocalizationMode(LocalizationMode mode) {
        this.localizationMode = mode;
    }

    public LocalizationMode getLocalizationMode() {
        return localizationMode;
    }

    public void setTargetPosition(int target) {
        int boundedTarget = Range.clip(target, MIN_HEIGHT, MAX_HEIGHT);
        isManualMode = false;
        this.targetPosition = boundedTarget;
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
        int currentPos = getLiftPosition();
        this.targetPosition = Range.clip(currentPos, MIN_HEIGHT, MAX_HEIGHT);
        this.isManualMode = false;
        this.manualPower = 0.0;
    }

    public void setLimitBypass(boolean bypass) {
        this.isLimitBypassEnabled = bypass;
    }

    public boolean isLimitBypassEnabled() {
        return isLimitBypassEnabled;
    }

    public void setServoInverted(boolean inverted) {
        this.isServoInverted = inverted;
        if (liftServo != null) {
            liftServo.setDirection(inverted ? CRServo.Direction.REVERSE : CRServo.Direction.FORWARD);
        }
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

    public int getRawEncoderPosition() {
        return (liftEncoder != null) ? liftEncoder.getCurrentPosition() : 0;
    }

    public boolean isBottomLimitPressed() {
        return bottomLimitSwitch != null && bottomLimitSwitch.isPressed();
    }

    public boolean isTopLimitPressed() {
        return topLimitSwitch != null && topLimitSwitch.isPressed();
    }

    public boolean isLimitPressed() {
        return isBottomLimitPressed();
    }

    public int getLiftPosition() {
        if ((localizationMode == LocalizationMode.ENCODER || localizationMode == LocalizationMode.BOTH) && liftEncoder != null) {
            int delta = liftEncoder.getCurrentPosition() - encoderOffset;
            return isEncoderInverted ? -delta : delta;
        }
        if (isBottomLimitPressed()) {
            estimatedPosition = MIN_HEIGHT;
        } else if (isTopLimitPressed()) {
            estimatedPosition = MAX_HEIGHT;
        }
        return estimatedPosition;
    }

    public void resetEncoders() {
        if (liftEncoder != null) {
            encoderOffset = liftEncoder.getCurrentPosition();
        }
        estimatedPosition = MIN_HEIGHT;
    }

    public void reset() {
        resetEncoders();
    }

    public void update() {
        int currentPos = getLiftPosition();

        if (isBottomLimitPressed()) {
            if (getLiftPosition() != 0) {
                resetEncoders();
            }
            estimatedPosition = MIN_HEIGHT;
        } else if (isTopLimitPressed()) {
            estimatedPosition = MAX_HEIGHT;
        }

        if (isManualMode) {
            applyPower(manualPower, currentPos);
            return;
        }

        double motorPower = 0.0;
        int error = targetPosition - currentPos;

        if (localizationMode == LocalizationMode.LIMIT_SWITCHES && liftEncoder == null) {
            if (targetPosition <= MIN_HEIGHT + TOLERANCE) {
                motorPower = isBottomLimitPressed() ? 0.0 : -LIFT_SPEED;
            } else if (targetPosition >= MAX_HEIGHT - TOLERANCE) {
                motorPower = isTopLimitPressed() ? 0.0 : LIFT_SPEED;
            } else {
                if (Math.abs(error) > TOLERANCE) {
                    motorPower = (error > 0) ? LIFT_SPEED : -LIFT_SPEED;
                }
            }
        } else {
            if (Math.abs(error) > TOLERANCE) {
                motorPower = (error > 0) ? LIFT_SPEED : -LIFT_SPEED;
            }
        }

        applyPower(motorPower, currentPos);
    }

    private void applyPower(double power, int currentPos) {
        double safePower = power;

        if (!isLimitBypassEnabled) {
            if (isBottomLimitPressed() && safePower < 0) {
                safePower = 0;
            }

            if (isTopLimitPressed() && safePower > 0) {
                safePower = 0;
            }

            if (localizationMode != LocalizationMode.LIMIT_SWITCHES && liftEncoder != null) {
//                if (currentPos >= MAX_HEIGHT && safePower > 0) safePower = 0;
//                if (currentPos <= MIN_HEIGHT && safePower < 0) safePower = 0;
            }
        }

        if (liftServo != null) {
            liftServo.setPower(safePower);
        }

        if (liftEncoder == null && safePower != 0) {
            if (safePower > 0 && estimatedPosition < MAX_HEIGHT) {
                estimatedPosition += 15;
            } else if (safePower < 0 && estimatedPosition > MIN_HEIGHT) {
                estimatedPosition -= 15;
            }
            estimatedPosition = Range.clip(estimatedPosition, MIN_HEIGHT, MAX_HEIGHT);
        }
    }

    public boolean atTarget() {
        if (targetPosition <= MIN_HEIGHT + TOLERANCE && isBottomLimitPressed()) {
            return true;
        }
        if (targetPosition >= MAX_HEIGHT - TOLERANCE && isTopLimitPressed()) {
            return true;
        }
        return Math.abs(targetPosition - getLiftPosition()) <= TOLERANCE;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Lift Mode", localizationMode);
        telemetry.addData("Lift Manual Mode", isManualMode);
        telemetry.addData("Lift Limit Bypass", isLimitBypassEnabled ? "BYPASSED (OVERRIDE)" : "ACTIVE (PROTECTED)");
        telemetry.addData("Lift Encoder Sensor", liftEncoder != null ? "FOUND (" + liftEncoder.getDeviceName() + ")" : "NULL / NOT FOUND");
        telemetry.addData("Lift Raw Encoder Ticks", getRawEncoderPosition());
        telemetry.addData("Lift Offset Ticks", encoderOffset);
        telemetry.addData("Lift Calculated Pos", getLiftPosition());
        telemetry.addData("Lift Target Pos", targetPosition);
        telemetry.addData("Lift Bottom Limit", isBottomLimitPressed());
        telemetry.addData("Lift Top Limit", isTopLimitPressed());
        telemetry.addData("Lift Servo Power", liftServo != null ? liftServo.getPower() : 0.0);
    }
}
