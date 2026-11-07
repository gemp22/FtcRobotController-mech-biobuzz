package org.firstinspires.ftc.teamcode.util;


import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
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

    /**
     * Full Constructor: Accepts single CRServo, optional encoder, and dual limit switches.
     *
     * @param liftServo Continuous rotation servo actuating the lift.
     * @param liftEncoder Encoder motor or external encoder for height ticks.
     * @param bottomLimitSwitch Zero-point bottom hardware tactile limit sensor.
     * @param topLimitSwitch Top boundary hardware tactile limit sensor.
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
            liftEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            liftEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        if (liftServo != null) {
            liftServo.setPower(0);
        }
    }

    /**
     * Configures the active localization mode.
     * @param mode Selected mode: ENCODER, LIMIT_SWITCHES, or BOTH.
     */
    public void setLocalizationMode(LocalizationMode mode) {
        this.localizationMode = mode;
    }

    public LocalizationMode getLocalizationMode() {
        return localizationMode;
    }

    /**
     * Sets target position coordinate in encoder ticks.
     * Clamps values safely within structural boundaries.
     * @param target Desired destination height coordinate.
     */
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

    /**
     * Sets open-loop raw power scaling factors, switching to manual mode.
     * @param power Direct power command from -1.0 (downwards) to 1.0 (upwards).
     */
    public void setPower(double power) {
        isManualMode = true;
        manualPower = Range.clip(power, -1.0, 1.0);
    }

    /**
     * Evaluates bottom limit switch state.
     * @return True if carriage is contacting physical bottom limit switch.
     */
    public boolean isBottomLimitPressed() {
        return bottomLimitSwitch != null && bottomLimitSwitch.isPressed();
    }

    /**
     * Evaluates top limit switch state.
     * @return True if carriage is contacting physical top limit switch.
     */
    public boolean isTopLimitPressed() {
        return topLimitSwitch != null && topLimitSwitch.isPressed();
    }

    /**
     * Evaluates the bottom limit switch (for backward compatibility).
     * @return True if bottom limit switch is pressed.
     */
    public boolean isLimitPressed() {
        return isBottomLimitPressed();
    }

    /**
     * Collects lift position according to current localization mode.
     * @return Current lift height in encoder ticks or estimated height ticks.
     */
    public int getLiftPosition() {
        if ((localizationMode == LocalizationMode.ENCODER || localizationMode == LocalizationMode.BOTH) && liftEncoder != null) {
            return liftEncoder.getCurrentPosition();
        }
        // In LIMIT_SWITCHES mode, return estimated position based on limit switches
        if (isBottomLimitPressed()) {
            estimatedPosition = MIN_HEIGHT;
        } else if (isTopLimitPressed()) {
            estimatedPosition = MAX_HEIGHT;
        }
        return estimatedPosition;
    }

    /**
     * Resets encoder counts cleanly to zero points.
     */
    public void resetEncoders() {
        if (liftEncoder != null) {
            liftEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            liftEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        estimatedPosition = MIN_HEIGHT;
    }

    /**
     * Flushes internal operational state registers.
     */
    public void reset() {
        resetEncoders();
    }

    /**
     * Periodic update method. Evaluates positioning and outputs power commands to the CRServo.
     */
    public void update() {
        int currentPos = getLiftPosition();

        // Auto-zero encoder on hitting bottom limit switch in BOTH or LIMIT_SWITCHES mode
        if (isBottomLimitPressed()) {
            if (liftEncoder != null && Math.abs(liftEncoder.getCurrentPosition()) > 10) {
                resetEncoders();
            }
            estimatedPosition = MIN_HEIGHT;
        } else if (isTopLimitPressed()) {
            estimatedPosition = MAX_HEIGHT;
        }

        // --- MANUAL MODE ---
        if (isManualMode) {
            applyPower(manualPower, currentPos);
            return;
        }

        // --- AUTOMATIC NON-PID MODE ---
        double motorPower = 0.0;
        int error = targetPosition - currentPos;

        if (localizationMode == LocalizationMode.LIMIT_SWITCHES && liftEncoder == null) {
            // Target positioning driven by limit switches
            if (targetPosition <= MIN_HEIGHT + TOLERANCE) {
                motorPower = isBottomLimitPressed() ? 0.0 : -LIFT_SPEED;
            } else if (targetPosition >= MAX_HEIGHT - TOLERANCE) {
                motorPower = isTopLimitPressed() ? 0.0 : LIFT_SPEED;
            } else {
                // Intermediate position bang-bang tracking
                if (Math.abs(error) > TOLERANCE) {
                    motorPower = (error > 0) ? LIFT_SPEED : -LIFT_SPEED;
                }
            }
        } else {
            // Encoder or Both mode bang-bang tracking
            if (Math.abs(error) > TOLERANCE) {
                motorPower = (error > 0) ? LIFT_SPEED : -LIFT_SPEED;
            }
        }

        applyPower(motorPower, currentPos);
    }

    /**
     * Applies safe power to the CRServo after enforcing limit switch and software boundary protections.
     * @param power Candidate power command.
     * @param currentPos Current calculated vertical height tick level.
     */
    private void applyPower(double power, int currentPos) {
        double safePower = power;

        // Bottom limit safety: block downwards motion if bottom limit switch pressed
        if (isBottomLimitPressed() && safePower < 0) {
            safePower = 0;
        }

        // Top limit safety: block upwards motion if top limit switch pressed
        if (isTopLimitPressed() && safePower > 0) {
            safePower = 0;
        }

        // Encoder software position boundary safety
        if (localizationMode != LocalizationMode.LIMIT_SWITCHES && liftEncoder != null) {
            if (currentPos >= MAX_HEIGHT && safePower > 0) safePower = 0;
            if (currentPos <= MIN_HEIGHT && safePower < 0) safePower = 0;
        }

        if (liftServo != null) {
            liftServo.setPower(safePower);
        }

        // Update estimated position tracking when moving without encoder
        if (liftEncoder == null && safePower != 0) {
            if (safePower > 0 && estimatedPosition < MAX_HEIGHT) {
                estimatedPosition += 15;
            } else if (safePower < 0 && estimatedPosition > MIN_HEIGHT) {
                estimatedPosition -= 15;
            }
            estimatedPosition = Range.clip(estimatedPosition, MIN_HEIGHT, MAX_HEIGHT);
        }
    }

    /**
     * Checks if lift position is at target within tolerance or limit switch reached.
     * @return True if target location is achieved.
     */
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
        telemetry.addData("Lift Target Pos", targetPosition);
        telemetry.addData("Lift Current Pos", getLiftPosition());
        telemetry.addData("Lift Bottom Limit", isBottomLimitPressed());
        telemetry.addData("Lift Top Limit", isTopLimitPressed());
        telemetry.addData("Lift Servo Power", liftServo != null ? liftServo.getPower() : 0.0);
    }
}
