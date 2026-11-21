package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.util.FlowerWedge;
import org.firstinspires.ftc.teamcode.util.HuskyLensUtil;
import org.firstinspires.ftc.teamcode.util.UdpClientPlot;

import java.util.Locale;

/**
 * The Intake subsystem is responsible for collecting game pieces from the field,
 * transporting them internally via dual motors (intake motor and feeder motor),
 * and managing lift and deployment positioning.
 */
public class Intake {
    private final FlowerWedge wedgeController;

    // --- Height Presets (Encoder Ticks) ---
    public static final int POSITION_BOTTOM = 0;
    public static final int POSITION_MIDDLE = 1350;
    public static final int POSITION_TOP = 2690;
    public static final int POSITION_TOLERANCE = 25;

    // --- State Variables ---
    public boolean isLimitPressed = false;
    private LiftState currentLiftState = LiftState.MANUAL;
    public double manualPower = 0;

    /**
     * Enumeration representing the control modes / location states of the Lift.
     */
    public enum LiftState {
        BOTTOM,
        TOP,
        MIDDLE,
        MANUAL
    }

    /**
     * Position state for feeder mechanism.
     */
    public enum FeederPosition {
        UP,
        DOWN
    }

    /**
     * Height/Deploy position state for the intake assembly.
     */
    public enum IntakePosition {
        UP,
        MID,
        LOW
    }

    // =========================================================================
    // CONSTANTS
    // =========================================================================

    private static final double TICKS_PER_REVOLUTION = 28.0;

    // Intake deployment servo position constants
    private static final double INTAKE_SERVO_UP_POS = 0.1;
    private static final double INTAKE_SERVO_MID_POS = 0.25;
    private static final double INTAKE_SERVO_LOW_POS = 0.43;

    // =========================================================================
    // HARDWARE
    // =========================================================================

    private final HuskyLensUtil intakeCamera;

    private final Servo intakeServo;
    private final DcMotorEx intakeMotor;
    private final DcMotorEx feederMotor;

    // =========================================================================
    // STATE VARIABLES
    // =========================================================================

    private IntakePosition currentIntakePosition = IntakePosition.UP;
    private double currentIntakePostionTicks = 0.0;
    private double previousIntakePosition = 0.0;

    private double intakePower = 0.0;
    private double feederPower = 0.0;

    private double forwardRPM = 2200.0;

    // --- DEBUGGING ---
    private boolean isDebugEnabled = false;
    private UdpClientPlot plotClient;
    private String plotClientHost = "192.168.43.100";
    private int plotClientPort = 7778;

    // =========================================================================
    // CONSTRUCTOR
    // =========================================================================

    /**
     * Constructs the Intake subsystem and maps hardware components directly from RobotHardware.
     *
     * @param robot The initialized RobotHardware instance containing hardware mappings.
     */
    public Intake(RobotHardware robot) {
        this.intakeMotor = robot.intakeMotor;
        this.feederMotor = robot.feederMotor;
        this.intakeServo = robot.intakeServo;

        if (this.intakeMotor != null) {
            this.intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            this.intakeMotor.setDirection(DcMotor.Direction.FORWARD);
            this.intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        if (this.feederMotor != null) {
            this.feederMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            this.feederMotor.setDirection(DcMotor.Direction.REVERSE);
            this.feederMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        this.intakeCamera = new HuskyLensUtil(robot);
        this.wedgeController = new FlowerWedge(robot.liftServo, robot.liftEncoder, robot.liftLimitSwitchBottom, robot.liftLimitSwitchTop);
    }

    // =========================================================================
    // SUBSYSTEM LIFECYCLE & UPDATE METHODS
    // =========================================================================

    /**
     * Periodic update method called during loop execution. Applies powers directly to
     * intakeMotor and feederMotor based on current state and updates hardware heartbeats.
     */
    public void update() {
        if (intakeMotor != null) intakeMotor.setPower(intakePower);
        if (feederMotor != null) feederMotor.setPower(feederPower);

        intakeCamera.update();
        wedgeController.update();

        isLimitPressed = wedgeController.isBottomLimitPressed();

        if (isDebugEnabled && plotClient != null) {
            long time = System.currentTimeMillis();
            plotClient.sendLineY(time, getIntakeRPM(), 1);
            plotClient.sendLineY(time, getFeederRPM(), 2);
            plotClient.sendLineY2(time, intakePower, 1);
            plotClient.sendLineY2(time, feederPower, 2);

            double intakeAmp = (intakeMotor != null) ? intakeMotor.getCurrent(CurrentUnit.AMPS) : 0.0;
            double feederAmp = (feederMotor != null) ? feederMotor.getCurrent(CurrentUnit.AMPS) : 0.0;
            plotClient.sendLineY2(time, intakeAmp, 3);
            plotClient.sendLineY2(time, feederAmp, 4);

            plotClient.sendKeyValue(time, "Intake Servo Ticks", String.format(Locale.US, "%.3f", currentIntakePostionTicks));
            plotClient.sendKeyValue(time, "Intake Preset", currentIntakePosition.toString());
            plotClient.sendKeyValue(time, "Lift Pos Ticks", String.valueOf(wedgeController.getLiftPosition()));
            plotClient.sendKeyValue(time, "Ball Detected", isBallInFront() ? "YES" : "NO");
        }
    }

    public FlowerWedge getWedgeController() {
        return wedgeController;
    }

    public void setLiftState(LiftState state) {
        this.currentLiftState = state;
        switch (state) {
            case BOTTOM:
                wedgeController.setTargetPosition(POSITION_BOTTOM);
                break;
            case MIDDLE:
                wedgeController.setTargetPosition(POSITION_MIDDLE);
                break;
            case TOP:
                wedgeController.setTargetPosition(POSITION_TOP);
                break;
            case MANUAL:
                wedgeController.setPower(manualPower);
                break;
        }
    }

    public LiftState getLiftState() {
        return currentLiftState;
    }

    public void setLiftPower(double power) {
        this.manualPower = power;
        this.currentLiftState = LiftState.MANUAL;
        wedgeController.setPower(power);
    }

    /**
     * Stops all intake motors.
     */
    public void stop() {
        intakePower = 0.0;
        feederPower = 0.0;
        if (intakeMotor != null) intakeMotor.setPower(0.0);
        if (feederMotor != null) feederMotor.setPower(0.0);
    }

    // =========================================================================
    // INTAKE & FEEDER DIRECT MOTOR CONTROL METHODS
    // =========================================================================

    /**
     * Sets active power for the main front intake motor.
     */
    public void setIntakePower(double power) {
        intakePower = Range.clip(power, -1.0, 1.0);
    }

    /**
     * Sets active power for the internal feeder motor.
     */
    public void setFeederPower(double power) {
        feederPower = Range.clip(power, -1.0, 1.0);
    }

    /**
     * Sets power levels for both intake and feeder motors simultaneously.
     */
    public void setPowers(double intakePwr, double feederPwr) {
        setIntakePower(intakePwr);
        setFeederPower(feederPwr);
    }

    public void incrementIntakePower(double increment) {
        setIntakePower(intakePower + increment);
    }

    public void incrementFeederPower(double increment) {
        setFeederPower(feederPower + increment);
    }

    public double getIntakePower() {
        return intakePower;
    }

    public double getFeederPower() {
        return feederPower;
    }

    /**
     * Gets calculated RPM for the main intake motor.
     */
    public double getIntakeRPM() {
        if (intakeMotor == null) return 0.0;
        return (intakeMotor.getVelocity() * 60.0) / TICKS_PER_REVOLUTION;
    }

    /**
     * Gets calculated RPM for the internal feeder motor.
     */
    public double getFeederRPM() {
        if (feederMotor == null) return 0.0;
        return (feederMotor.getVelocity() * 60.0) / TICKS_PER_REVOLUTION;
    }

    public DcMotorEx getIntakeMotor() {
        return intakeMotor;
    }

    public DcMotorEx getFeederMotor() {
        return feederMotor;
    }

    public void setForwardRPM(double rpm) {
        this.forwardRPM = rpm;
    }

    public double getForwardRPM() {
        return forwardRPM;
    }

    // =========================================================================
    // SERVO CONTROL METHODS
    // =========================================================================

    public void setIntakePosition(IntakePosition position) {
        if (intakeServo == null) return;
        switch (position) {
            case UP:
                intakeServo.setPosition(INTAKE_SERVO_UP_POS);
                currentIntakePostionTicks = INTAKE_SERVO_UP_POS;
                previousIntakePosition = INTAKE_SERVO_UP_POS;
                break;
            case MID:
                intakeServo.setPosition(INTAKE_SERVO_MID_POS);
                currentIntakePostionTicks = INTAKE_SERVO_MID_POS;
                previousIntakePosition = INTAKE_SERVO_MID_POS;
                break;
            case LOW:
                intakeServo.setPosition(INTAKE_SERVO_LOW_POS);
                currentIntakePostionTicks = INTAKE_SERVO_LOW_POS;
                previousIntakePosition = INTAKE_SERVO_LOW_POS;
                break;
        }
    }

    public void setIntakePositionTicks(double ticks) {
        intakeServo.setPosition(ticks);
    }

    public void setIntakePositions(IntakePosition position) {
        currentIntakePosition = position;
    }

    public IntakePosition getIntakePosition() {
        return currentIntakePosition;
    }

    public double getIntakePositionTicks() {
        return currentIntakePostionTicks;
    }



    public void incrementIntakePosition(double increment) {
        if (intakeServo != null) {
            intakeServo.setPosition(previousIntakePosition + increment);
            previousIntakePosition = previousIntakePosition + increment;
        }
    }

    // =========================================================================
    // CAMERA & SENSOR METHODS
    // =========================================================================

    public void enableCameraSensing(boolean enable) {
    }

    public boolean isBallInFront() {
        return intakeCamera.isBallDetected();
    }

    public int getFrontBallPositionX() {
        if (intakeCamera.isClusterDetected()) {
            return intakeCamera.getBestCluster().centerX;
        }
        return (intakeCamera.getBestBall() != null) ? intakeCamera.getBestBall().x : -1;
    }

    public double lastBallTime() {
        return intakeCamera.getLastBallDetected();
    }

    public void setDebug(boolean enable) {
        if (enable && !this.isDebugEnabled) {
            this.isDebugEnabled = true;
            if (plotClient == null) {
                plotClient = new UdpClientPlot(plotClientHost, plotClientPort);
                if (plotClient.isInitialized()) {
                    long initTime = System.currentTimeMillis();
                    plotClient.sendYUnits(initTime, "RPM");
                    plotClient.sendYLimits(initTime, 6000.0, -6000.0);
                    plotClient.sendYUnits2(initTime + 1, "Power / Current(A)");
                    plotClient.sendYLimits2(initTime + 1, 10.0, -1.0);

                    plotClient.sendSeriesNameLine(initTime + 2, "Intake RPM", 1);
                    plotClient.sendSeriesNameLine(initTime + 3, "Feeder RPM", 2);
                    plotClient.sendSeriesNameLine2(initTime + 4, "Intake Power", 1);
                    plotClient.sendSeriesNameLine2(initTime + 5, "Feeder Power", 2);
                    plotClient.sendSeriesNameLine2(initTime + 6, "Intake Current (A)", 3);
                    plotClient.sendSeriesNameLine2(initTime + 7, "Feeder Current (A)", 4);

                    plotClient.sendTextMarker(initTime + 8, "Intake Subsystem Debug Enabled", "top");
                }
            }
        } else if (!enable && this.isDebugEnabled) {
            this.isDebugEnabled = false;
            closeDebug();
        }
    }

    public void setDebug(boolean enable, String host, int port) {
        this.plotClientHost = host;
        this.plotClientPort = port;
        setDebug(enable);
    }

    public void setDebug(int sensorIndex) {
        setDebug(sensorIndex >= 0);
    }

    public boolean isDebugEnabled() {
        return isDebugEnabled;
    }

    public void closeDebug() {
        if (plotClient != null) {
            plotClient.close();
            plotClient = null;
        }
        this.isDebugEnabled = false;
    }

    // --- Motor Sensor & State Getters ---

    public int getIntakeEncoderPosition() {
        return (intakeMotor != null) ? intakeMotor.getCurrentPosition() : 0;
    }

    public int getFeederEncoderPosition() {
        return (feederMotor != null) ? feederMotor.getCurrentPosition() : 0;
    }

    public double getIntakeVelocity() {
        return (intakeMotor != null) ? intakeMotor.getVelocity() : 0.0;
    }

    public double getFeederVelocity() {
        return (feederMotor != null) ? feederMotor.getVelocity() : 0.0;
    }

    public double getIntakeCurrentAmps() {
        return (intakeMotor != null) ? intakeMotor.getCurrent(CurrentUnit.AMPS) : 0.0;
    }

    public double getFeederCurrentAmps() {
        return (feederMotor != null) ? feederMotor.getCurrent(CurrentUnit.AMPS) : 0.0;
    }

    // =========================================================================
    // TELEMETRY METHODS
    // =========================================================================

    public void addIntakeCameraTelemetry(Telemetry telemetry) {
        intakeCamera.addTelemetry(telemetry);
    }

    public void addDebugTelemetry(Telemetry telemetry) {
        telemetry.addLine("\n=== INTAKE SUBSYSTEM DIAGNOSTICS ===");
        telemetry.addData("Intake Motor", intakeMotor != null ? "CONNECTED" : "NOT FOUND");
        telemetry.addData("  > Power", "%.2f", intakePower);
        telemetry.addData("  > RPM / Velocity", "%.0f RPM (%.1f t/s)", getIntakeRPM(), getIntakeVelocity());
        telemetry.addData("  > Encoder Ticks", getIntakeEncoderPosition());
        telemetry.addData("  > Current Draw", "%.2f A", getIntakeCurrentAmps());

        telemetry.addData("Feeder Motor", feederMotor != null ? "CONNECTED" : "NOT FOUND");
        telemetry.addData("  > Power", "%.2f", feederPower);
        telemetry.addData("  > RPM / Velocity", "%.0f RPM (%.1f t/s)", getFeederRPM(), getFeederVelocity());
        telemetry.addData("  > Encoder Ticks", getFeederEncoderPosition());
        telemetry.addData("  > Current Draw", "%.2f A", getFeederCurrentAmps());

        telemetry.addData("Intake Servo Pos Ticks", "%.3f (Preset: %s)", currentIntakePostionTicks, currentIntakePosition);

        telemetry.addLine("\n--- VISION (HuskyLens) ---");
        addIntakeCameraTelemetry(telemetry);

        telemetry.addLine("\n--- FLOWER WEDGE LIFT ---");
        if (wedgeController != null) {
            wedgeController.addTelemetry(telemetry);
        }
    }
}
