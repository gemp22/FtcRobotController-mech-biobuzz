package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.util.FlowerWedge;
import org.firstinspires.ftc.teamcode.util.HuskyLensUtil;
import org.firstinspires.ftc.teamcode.util.UdpClientPlot;

import java.util.Locale;

/**
 - The Intake subsystem is responsible for collecting game pieces from the field,
 - transporting them internally via dual motors (intake motor and feeder motor),
 - and managing lift and deployment positioning.
 */
public class Intake {

    // --- ENUMS & PRESET CONSTANTS ---

    /**
     - Enumeration representing control mode (POWER vs PID velocity control).
     */
    public enum ControlMode {
        POWER,
        PID
    }

    /**
     - Enumeration representing the control modes / location states of the Lift.
     */
    public enum LiftState {
        BOTTOM,
        TOP,
        MIDDLE,
        MANUAL
    }

    /**
     - Position state for feeder mechanism.
     */
    public enum FeederState {
        ON,
        OFF,
        REVERSE
    }

    /**
     - Height/Deploy position state for the intake assembly.
     */
    public enum IntakePosition {
        UP,
        MID,
        LOW
    }

    // Height presets (encoder ticks)
    public static final int POSITION_BOTTOM = 0;
    public static final int POSITION_MIDDLE = 1350;
    public static final int POSITION_TOP = 16500;
    public static final int POSITION_TOLERANCE = 25;

    // Mechanical & servo constants
    private static final double TICKS_PER_REVOLUTION = 28.0; // Intake and feeder motors
    private static final double MAX_TARGET_RPM = 6000.0;
    private static final double HOLD_RPM = -50.0;
    private static final double FEEDER_RESEND_MS = 500.0; // Repeat an unchanged speed this often, in case the hub lost it

    // Intake deployment servo position constants
    private static final double INTAKE_SERVO_UP_POS = 0.0;
    private static final double INTAKE_SERVO_MID_POS = 0.25;
    private static final double INTAKE_SERVO_LOW_POS = 0.40;


    // --- HARDWARE & SUBCONTROLLERS ---

    private final HuskyLensUtil intakeCamera;
    private final FlowerWedge wedgeController;

    private final Servo intakeServo;
    private final DcMotorEx intakeMotor;
    private final DcMotorEx feederMotor;
    private final DigitalChannel beam1;
    private final DigitalChannel beam2;
    private final DigitalChannel beam3;
    private final DigitalChannel beam4;



    // --- STATE VARIABLES ---

    // Subsystem states
    private ControlMode feederControlMode = ControlMode.PID;
    private ControlMode intakeControlMode = ControlMode.POWER;
    private IntakePosition currentIntakePosition = IntakePosition.UP;
    private FeederState currentFeederState = FeederState.OFF;
    private LiftState currentLiftState = LiftState.MANUAL;

    // Motor & servo outputs
    private double currentIntakePostionTicks = 0.0;
    private double previousIntakePosition = 0.0;
    private double intakePower = 0.0;
    private double feederPower = 0.2;
    private double shootingTargetRPM = 4000.0;
    private double intakeTargetRPM = 0.0;
    private double feederTargetRPM = 2000.0;
    private double stagingTargetRPM = 200.0;
    public double manualPower = 0;
    private double forwardRPM = 2200.0;

    private boolean shooting = false;

    // Last speed sent to the feeder (NaN = unknown, so the next one is always sent)
    private double lastFeederVelocity = Double.NaN;
    private final ElapsedTime feederSendTimer = new ElapsedTime();

    // Sensor & limit flags
    public boolean isLimitPressed = false;

    // --- DEBOUNCE TIMERS & FILTER STATE ---
    private final ElapsedTime topBeamClearTimer = new ElapsedTime();
    private final ElapsedTime bottomBeamClearTimer = new ElapsedTime();
    private boolean topBeamDebounced = false;
    private boolean bottomBeamDebounced = false;

    // Time (in seconds) the beam must stay continuously CLEAR before declaring a ball gone
    private static final double BEAM_CLEAR_DEBOUNCE_TIME_S = 0.50; // 250 ms hold time

    // Debugging
    private boolean isDebugEnabled = false;
    private UdpClientPlot plotClient;
    private String plotClientHost = "192.168.43.100";
    private int plotClientPort = 7778;


    // --- CONSTRUCTOR ---

    /**
     - Constructs the Intake subsystem and maps hardware components directly from RobotHardware.
     - @param robot The initialized RobotHardware instance containing hardware mappings.
     */
    public Intake(RobotHardware robot) {
        this.intakeMotor = robot.intakeMotor;
        this.feederMotor = robot.feederMotor;
        this.intakeServo = robot.intakeServo;
        this.beam1 = robot.feederBeamOne;
        this.beam2 = robot.feederBeamTwo;
        this.beam3 = robot.feederBeamThree;
        this.beam4 = robot.feederBeamFour;


        if (this.intakeMotor != null) {
            this.intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            this.intakeMotor.setDirection(DcMotor.Direction.FORWARD);
            this.intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        }

        if (this.feederMotor != null) {
            this.feederMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            this.feederMotor.setDirection(DcMotor.Direction.REVERSE);
            this.feederMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//            this.feederMotor.setVelocityPIDFCoefficients(10.0, 3.6, 0.02, 2.3);
            this.feederMotor.setVelocityPIDFCoefficients(10,0.2,1, 13.3);
        }

        if (this.beam1 != null) beam1.setMode(DigitalChannel.Mode.INPUT);
        if (this.beam2 != null) beam2.setMode(DigitalChannel.Mode.INPUT);
        if (this.beam3 != null) beam3.setMode(DigitalChannel.Mode.INPUT);
        if (this.beam4 != null) beam4.setMode(DigitalChannel.Mode.INPUT);


        this.intakeCamera = new HuskyLensUtil(robot);
        this.wedgeController = new FlowerWedge(robot.liftServo, robot.liftEncoder, robot.liftLimitSwitchBottom, robot.liftLimitSwitchTop);
    }


    // --- SUBSYSTEM LIFECYCLE & UPDATE METHODS ---

    /**
     - Periodic update method called during loop execution. Applies powers directly to
     - intakeMotor and feederMotor based on current state and updates hardware heartbeats.
     */
    public void update() {
        // Evaluate raw beam break states
        boolean rawTopBlocked = isBeam1Blocked() || isBeam2Blocked();
        boolean rawBottomBlocked = isBeam3Blocked() || isBeam4Blocked();

        // Top Beam OFF-Delay Debounce Filter (holds blocked state over holes/flickers)
        if (rawTopBlocked) {
            topBeamDebounced = true;
            topBeamClearTimer.reset();
        } else {
            if (topBeamClearTimer.seconds() > BEAM_CLEAR_DEBOUNCE_TIME_S) {
                topBeamDebounced = false;
            }
        }

        // Bottom Beam OFF-Delay Debounce Filter (holds blocked state over holes/flickers)
        if (rawBottomBlocked) {
            bottomBeamDebounced = true;
            bottomBeamClearTimer.reset();
        } else {
            if (bottomBeamClearTimer.seconds() > BEAM_CLEAR_DEBOUNCE_TIME_S) {
                bottomBeamDebounced = false;
            }
        }

        if (intakeControlMode == ControlMode.PID) {
            if (intakeMotor != null) {
                if (intakeTargetRPM == 0) {
                    intakeMotor.setPower(0);
                } else {
                    double targetTicksPerSecond = (intakeTargetRPM * TICKS_PER_REVOLUTION) / 60.0;
                    intakeMotor.setVelocity(targetTicksPerSecond);
                }
            }
        } else {
            if (intakeMotor != null) intakeMotor.setPower(intakePower);
        }

        if (feederControlMode == ControlMode.PID) {
            if (feederMotor != null) {
                if (shooting) { // If the Trigger is Pulled
                    double targetShootingVelocity = (shootingTargetRPM * TICKS_PER_REVOLUTION) / 60.0;
                    sendFeederVelocity(targetShootingVelocity);
                } else if (topBeamBroken()) {
                    double targetHoldVelocity = (HOLD_RPM * TICKS_PER_REVOLUTION) / 60.0;
                    sendFeederVelocity(targetHoldVelocity);
                } else if (bottomBeamBroken()) {
                    double targetSlowFeedingVelocity = (stagingTargetRPM * TICKS_PER_REVOLUTION) / 60.0;
                    sendFeederVelocity(targetSlowFeedingVelocity);
                } else {
                    double targetFeedingVelocity = (feederTargetRPM * TICKS_PER_REVOLUTION) / 60.0;
                    sendFeederVelocity(targetFeedingVelocity);
                }
//                if (!shooting) {
//                    if (bottomBeamBroken()){
//                        double targetTicksPerSecond = (600 * TICKS_PER_REVOLUTION) / 60.0;
//                        feederMotor.setVelocity(targetTicksPerSecond);
//                    }
//                    if (topBeamBroken()) {
//                        feederMotor.setPower(0);
//                    } else {
//                        if (feederTargetRPM == 0) {
//                            feederMotor.setPower(0);
//                        } else {
//                            double targetTicksPerSecond = (feederTargetRPM * TICKS_PER_REVOLUTION) / 60.0;
//                            feederMotor.setVelocity(targetTicksPerSecond);
//                        }
//                    }
//                } else {
//                    double targetTicksPerSecond = (shootingTargetRPM * TICKS_PER_REVOLUTION) / 60.0;
//                    feederMotor.setVelocity(targetTicksPerSecond);
//                }
            }
        } else {
//            if (feederMotor != null) {
//                if (!shooting) {
//                    if (beamBroken()) {
//                        feederMotor.setPower(0);
//                    } else {
//                        feederMotor.setPower(feederPower);
//                    }
//                } else {
//                    feederMotor.setPower(shootingFeederPower);
//                }
//            }
        }

        intakeCamera.update();
        wedgeController.update();

        isLimitPressed = wedgeController.isBottomLimitPressed();

        if (isDebugEnabled && plotClient != null) {
            long time = System.currentTimeMillis();
            // Left Y-Axis (Y1) - RPMs (Lines 5..8 to avoid conflict with Shooter FlyWheels 1..4)
            plotClient.sendLineY(time, getIntakeRPM(), 5);
            plotClient.sendLineY(time, intakeTargetRPM, 6);
            plotClient.sendLineY(time, getFeederRPM(), 7);
            plotClient.sendLineY(time, feederTargetRPM, 8);

            // Right Y-Axis (Y2) - Powers & Beam Break Digital Levels (Lines 5..9 to avoid conflict with Shooter Y2 1..4)
            plotClient.sendLineY2(time, intakePower, 5);
            plotClient.sendLineY2(time, feederPower, 6);

            double b1 = isBeam1Blocked() ? 5.0 : 0.0;
            double b2 = isBeam2Blocked() ? 4.0 : 0.0;
            double bOverall = topBeamBroken() ? 3.0 : 0.0;

            plotClient.sendLineY2(time, b1, 7);
            plotClient.sendLineY2(time, b2, 8);
            plotClient.sendLineY2(time, bOverall, 9);

            plotClient.sendKeyValue(time, "Intake Control Mode", intakeControlMode.toString());
            plotClient.sendKeyValue(time, "Intake Control Mode", feederControlMode.toString());
            plotClient.sendKeyValue(time, "Intake Target RPM", String.format(Locale.US, "%.0f", intakeTargetRPM));
            plotClient.sendKeyValue(time, "Intake Actual RPM", String.format(Locale.US, "%.0f", getIntakeRPM()));
            plotClient.sendKeyValue(time, "Feeder Target RPM", String.format(Locale.US, "%.0f", feederTargetRPM));
            plotClient.sendKeyValue(time, "Feeder Actual RPM", String.format(Locale.US, "%.0f", getFeederRPM()));
            plotClient.sendKeyValue(time, "Beam 1 (Feeder 1)", isBeam1Blocked() ? "BLOCKED" : "CLEAR");
            plotClient.sendKeyValue(time, "Beam 2 (Feeder 2)", isBeam2Blocked() ? "BLOCKED" : "CLEAR");
            plotClient.sendKeyValue(time, "Overall Beam Status", topBeamBroken() ? "BLOCKED (FEEDER STOPPED)" : "CLEAR");
            plotClient.sendKeyValue(time, "Intake Servo Ticks", String.format(Locale.US, "%.3f", currentIntakePostionTicks));
            plotClient.sendKeyValue(time, "Intake Preset", currentIntakePosition.toString());
            plotClient.sendKeyValue(time, "Lift Pos Ticks", String.valueOf(wedgeController.getLiftPosition()));
            plotClient.sendKeyValue(time, "Ball Detected", isBallInFront() ? "YES" : "NO");
        }
    }

    /**
     - Sends the feeder speed only when it changes, because the SDK sends every setVelocity() call to the hub.
     */
    private void sendFeederVelocity(double ticksPerSecond) {
        if (ticksPerSecond != lastFeederVelocity || feederSendTimer.milliseconds() >= FEEDER_RESEND_MS) {
            feederMotor.setVelocity(ticksPerSecond);
            lastFeederVelocity = ticksPerSecond;
            feederSendTimer.reset();
        }
    }

    /**
     - Stops all intake motors.
     */
    public void stop() {
        intakePower = 0.0;
        feederPower = 0.0;
        intakeTargetRPM = 0.0;
        feederTargetRPM = 0.0;
        if (intakeMotor != null) intakeMotor.setPower(0.0);
        if (feederMotor != null) feederMotor.setPower(0.0);
        lastFeederVelocity = Double.NaN; // The motor no longer has the last speed we sent
    }


    // --- STATE & GET STATE METHODS ---

    // Set state methods
    public void setIntakeState(IntakePosition position) {
        this.currentIntakePosition = position;
        switch (position) {
            case UP:
                intakeServo.setPosition(INTAKE_SERVO_UP_POS);
                intakePower = 0;
                break;
            case MID:
                intakeServo.setPosition(INTAKE_SERVO_MID_POS);
                intakePower = 0;
                break;
            case LOW:
                intakeServo.setPosition(INTAKE_SERVO_LOW_POS);
                intakePower = 1.0;
                break;
        }
    }

    public void setFeederState(FeederState state) {
        this.currentFeederState = state;
        switch (state) {
            case ON:
                feederPower = 1.0;
                break;
            case OFF:
                feederPower = 0.0;
                break;
            case REVERSE:
                feederPower = -1.0;
                break;
        }
    }

    public void setWedgeState(LiftState state) {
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

    // Intake deployment state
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

    public void setIntakePositions(IntakePosition position) {
        currentIntakePosition = position;
    }

    public boolean getBeamBreak() {
        return topBeamBroken();
    }

    public void shoot(boolean shoot) {
        shooting = shoot;
    }

    public IntakePosition getIntakePosition() { return currentIntakePosition; }

    public boolean isBeam1Blocked() {
        return beam1 != null && !beam1.getState();
    }

    public boolean isBeam2Blocked() {
        return beam2 != null && !beam2.getState();
    }

    public boolean isBeam3Blocked() { return beam3 != null && !beam3.getState(); }
    public boolean isBeam4Blocked() { return beam4 != null && !beam4.getState(); }

    public boolean topBeamBroken() {
        return topBeamDebounced;
    }
    public boolean bottomBeamBroken() {
        return bottomBeamDebounced;
    }

    public boolean rawTopBeamBroken() {
        return isBeam1Blocked() || isBeam2Blocked();
    }
    public boolean rawBottomBeamBroken() {
        return isBeam3Blocked() || isBeam4Blocked();
    }

    public void setIntakePositionTicks(double ticks) {
        intakeServo.setPosition(ticks);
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

    // Feeder state
    public FeederState getFeederState() {
        return currentFeederState;
    }

    // Lift / wedge state
    public LiftState getLiftState() {
        return currentLiftState;
    }

    public FlowerWedge getWedgeController() {
        return wedgeController;
    }

    // Control Mode & PID Tuning State
    public void setIntakeControlMode(ControlMode mode) {
        this.intakeControlMode = mode;
    }

    public void setFeederControlMode(ControlMode mode) {
        this.feederControlMode = mode;
    }

    public ControlMode getIntakeControlMode() {
        return intakeControlMode;
    }
    public ControlMode getFeederControlMode() {
        return feederControlMode;
    }
public void toggleIntakeControlMode() {
        setIntakeControlMode(intakeControlMode == ControlMode.PID ? ControlMode.POWER : ControlMode.PID);
    }
    public void toggleFeederControlMode() {
        setFeederControlMode(feederControlMode == ControlMode.PID ? ControlMode.POWER : ControlMode.PID);
    }

    public void setIntakeTargetRPM(double rpm) {
        this.intakeTargetRPM = Range.clip(rpm, -MAX_TARGET_RPM, MAX_TARGET_RPM);
        this.intakePower = this.intakeTargetRPM / MAX_TARGET_RPM;
    }

    public void setFeederTargetRPM(double rpm) {
        this.feederTargetRPM = Range.clip(rpm, -MAX_TARGET_RPM, MAX_TARGET_RPM);
        this.feederPower = this.feederTargetRPM / MAX_TARGET_RPM;
    }

    public double getIntakeTargetRPM() {
        return intakeTargetRPM;
    }

    public double getFeederTargetRPM() {
        return feederTargetRPM;
    }

    public void setShootingTargetRPM(double rpm) {
        this.shootingTargetRPM = Range.clip(rpm, -MAX_TARGET_RPM, MAX_TARGET_RPM);
    }

    public double getShootingTargetRPM() {
        return shootingTargetRPM;
    }

    public void setStagingTargetRPM(double rpm) {
        this.stagingTargetRPM = Range.clip(rpm, -MAX_TARGET_RPM, MAX_TARGET_RPM);
    }

    public double getStagingTargetRPM() {
        return stagingTargetRPM;
    }

    public void setIntakePIDFCoefficients(double p, double i, double d, double f) {
        if (intakeMotor != null) {
            intakeMotor.setVelocityPIDFCoefficients(p, i, d, f);
        }
    }

    public void setFeederPIDFCoefficients(double p, double i, double d, double f) {
        if (feederMotor != null) {
            feederMotor.setVelocityPIDFCoefficients(p, i, d, f);
        }
    }

    public PIDFCoefficients getIntakePIDFCoefficients() {
        return intakeMotor != null ? intakeMotor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER) : new PIDFCoefficients();
    }

    public PIDFCoefficients getFeederPIDFCoefficients() {
        return feederMotor != null ? feederMotor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER) : new PIDFCoefficients();
    }

    private double roundVal(double val) {
        return Math.round(val * 10000.0) / 10000.0;
    }

    public void incrementP(double delta, int activeMotorIndex) {
        if (activeMotorIndex == 0 || activeMotorIndex < 0) {
            if (intakeMotor != null) {
                PIDFCoefficients c = getIntakePIDFCoefficients();
                setIntakePIDFCoefficients(roundVal(c.p + delta), c.i, c.d, c.f);
            }
        }
        if (activeMotorIndex == 1 || activeMotorIndex < 0) {
            if (feederMotor != null) {
                PIDFCoefficients c = getFeederPIDFCoefficients();
                setFeederPIDFCoefficients(roundVal(c.p + delta), c.i, c.d, c.f);
            }
        }
    }

    public void incrementI(double delta, int activeMotorIndex) {
        if (activeMotorIndex == 0 || activeMotorIndex < 0) {
            if (intakeMotor != null) {
                PIDFCoefficients c = getIntakePIDFCoefficients();
                setIntakePIDFCoefficients(c.p, roundVal(c.i + delta), c.d, c.f);
            }
        }
        if (activeMotorIndex == 1 || activeMotorIndex < 0) {
            if (feederMotor != null) {
                PIDFCoefficients c = getFeederPIDFCoefficients();
                setFeederPIDFCoefficients(c.p, roundVal(c.i + delta), c.d, c.f);
            }
        }
    }

    public void incrementD(double delta, int activeMotorIndex) {
        if (activeMotorIndex == 0 || activeMotorIndex < 0) {
            if (intakeMotor != null) {
                PIDFCoefficients c = getIntakePIDFCoefficients();
                setIntakePIDFCoefficients(c.p, c.i, roundVal(c.d + delta), c.f);
            }
        }
        if (activeMotorIndex == 1 || activeMotorIndex < 0) {
            if (feederMotor != null) {
                PIDFCoefficients c = getFeederPIDFCoefficients();
                setFeederPIDFCoefficients(c.p, c.i, roundVal(c.d + delta), c.f);
            }
        }
    }

    public void incrementF(double delta, int activeMotorIndex) {
        if (activeMotorIndex == 0 || activeMotorIndex < 0) {
            if (intakeMotor != null) {
                PIDFCoefficients c = getIntakePIDFCoefficients();
                setIntakePIDFCoefficients(c.p, c.i, c.d, roundVal(c.f + delta));
            }
        }
        if (activeMotorIndex == 1 || activeMotorIndex < 0) {
            if (feederMotor != null) {
                PIDFCoefficients c = getFeederPIDFCoefficients();
                setFeederPIDFCoefficients(c.p, c.i, c.d, roundVal(c.f + delta));
            }
        }
    }

    // Motor power & RPM state
    /**
     - Sets active power for the main front intake motor.
     */
    public void setIntakePower(double power) {
        intakePower = Range.clip(power, -1.0, 1.0);
        intakeTargetRPM = intakePower * MAX_TARGET_RPM;
    }

    public double getIntakePower() {
        return intakePower;
    }

    /**
     - Sets active power for the internal feeder motor.
     */
    public void setFeederPower(double power) {
        feederPower = Range.clip(power, -1.0, 1.0);
        feederTargetRPM = feederPower * MAX_TARGET_RPM;
    }

    public double getFeederPower() {
        return feederPower;
    }


    public double getShootingFeederPower() {
        return shootingTargetRPM;
    }

    /**
     - Sets power levels for both intake and feeder motors simultaneously.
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

    public void setForwardRPM(double rpm) {
        this.forwardRPM = rpm;
    }

    public double getForwardRPM() {
        return forwardRPM;
    }

    // Camera & sensor state
    /**
     * Turns the intake camera on or off. It is off by default, because reading it slows down the loop.
     * Turn it on before using any of the ball methods below, and off when done.
     */
    public void enableCameraSensing(boolean enable) {
        intakeCamera.setEnabled(enable);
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

    /**
     * Width in camera pixels of the best single ball, or 0 if none is visible. Bigger means closer.
     */
    public int getFrontBallWidth() {
        return (intakeCamera.getBestBall() != null) ? intakeCamera.getBestBall().width : 0;
    }

    public double lastBallTime() {
        return intakeCamera.getLastBallDetected();
    }


    // --- TESTING, DIAGNOSTICS & TELEMETRY METHODS ---

    // Motor sensor getters
    public DcMotorEx getIntakeMotor() {
        return intakeMotor;
    }

    public DcMotorEx getFeederMotor() {
        return feederMotor;
    }

    public int getIntakeEncoderPosition() {
        return (intakeMotor != null) ? intakeMotor.getCurrentPosition() : 0;
    }

    public int getFeederEncoderPosition() {
        return (feederMotor != null) ? feederMotor.getCurrentPosition() : 0;
    }

    /**
     - Gets calculated RPM for the main intake motor.
     */
    public double getIntakeRPM() {
        if (intakeMotor == null) return 0.0;
        return (intakeMotor.getVelocity() * 60.0) / TICKS_PER_REVOLUTION;
    }

    /**
     - Gets calculated RPM for the internal feeder motor.
     */
    public double getFeederRPM() {
        if (feederMotor == null) return 0.0;
        return (feederMotor.getVelocity() * 60.0) / TICKS_PER_REVOLUTION;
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

    // UDP plot debugging
    public void setDebug(boolean enable) {
        if (enable && !this.isDebugEnabled) {
            this.isDebugEnabled = true;
            if (plotClient == null) {
                plotClient = new UdpClientPlot(plotClientHost, plotClientPort);
                if (plotClient.isInitialized()) {
                    long initTime = System.currentTimeMillis();
                    plotClient.sendYUnits(initTime, "RPM");
                    plotClient.sendYLimits(initTime, 6000.0, -6000.0);
                    plotClient.sendYUnits2(initTime + 1, "Power / Beam Break Status");
                    plotClient.sendYLimits2(initTime + 1, 10.0, -1.0);

                    // Y1 Series (Lines 5..8 to avoid conflict with Shooter FlyWheels 1..4)
                    plotClient.sendSeriesNameLine(initTime + 2, "Intake RPM", 5);
                    plotClient.sendSeriesNameLine(initTime + 3, "Intake Target RPM", 6);
                    plotClient.sendSeriesNameLine(initTime + 4, "Feeder RPM", 7);
                    plotClient.sendSeriesNameLine(initTime + 5, "Feeder Target RPM", 8);

                    // Y2 Series (Lines 5..9 to avoid conflict with Shooter Y2 Lines 1..4)
                    plotClient.sendSeriesNameLine2(initTime + 6, "Intake Power", 5);
                    plotClient.sendSeriesNameLine2(initTime + 7, "Feeder Power", 6);
                    plotClient.sendSeriesNameLine2(initTime + 8, "Beam 1 Blocked", 7);
                    plotClient.sendSeriesNameLine2(initTime + 9, "Beam 2 Blocked", 8);
                    plotClient.sendSeriesNameLine2(initTime + 10, "Overall Beam Broken", 9);

                    plotClient.sendTextMarker(initTime + 11, "Intake Subsystem Debug Enabled", "top");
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

    // Telemetry
    public void addIntakeCameraTelemetry(Telemetry telemetry) {
        intakeCamera.addTelemetry(telemetry);
    }

    public void addDebugTelemetry(Telemetry telemetry) {
        telemetry.addLine("\n=== INTAKE SUBSYSTEM DIAGNOSTICS ===");
        telemetry.addData("Intake Control Mode", intakeControlMode);
        telemetry.addData("Feeder Control Mode", feederControlMode);

        telemetry.addData("Intake Motor", intakeMotor != null ? "CONNECTED" : "NOT FOUND");
        telemetry.addData("  > Power / Target RPM", "%.2f / %.0f RPM", intakePower, intakeTargetRPM);
        telemetry.addData("  > RPM / Velocity", "%.0f RPM (%.1f t/s)", getIntakeRPM(), getIntakeVelocity());
        telemetry.addData("  > Encoder Ticks", getIntakeEncoderPosition());
        telemetry.addData("  > Current Draw", "%.2f A", getIntakeCurrentAmps());
        PIDFCoefficients intakeCoeffs = getIntakePIDFCoefficients();
        telemetry.addData("  > PID Values", "P:%.5f, I:%.5f, D:%.5f, F:%.5f",
                intakeCoeffs.p, intakeCoeffs.i, intakeCoeffs.d, intakeCoeffs.f);

        telemetry.addData("Feeder Motor", feederMotor != null ? "CONNECTED" : "NOT FOUND");
        telemetry.addData("  > Power / Target RPM", "%.2f / %.0f RPM", feederPower, feederTargetRPM);
        telemetry.addData("  > RPM / Velocity", "%.0f RPM (%.1f t/s)", getFeederRPM(), getFeederVelocity());
        telemetry.addData("  > Encoder Ticks", getFeederEncoderPosition());
        telemetry.addData("  > Current Draw", "%.2f A", getFeederCurrentAmps());
        PIDFCoefficients feederCoeffs = getFeederPIDFCoefficients();
        telemetry.addData("  > PID Values", "P:%.5f, I:%.5f, D:%.5f, F:%.5f",
                feederCoeffs.p, feederCoeffs.i, feederCoeffs.d, feederCoeffs.f);

        telemetry.addData("Intake Servo Pos Ticks", "%.3f (Preset: %s)", currentIntakePostionTicks, currentIntakePosition);

        telemetry.addLine("\n--- VISION (HuskyLens) ---");
        addIntakeCameraTelemetry(telemetry);

        telemetry.addLine("\n--- FLOWER WEDGE LIFT ---");
        if (wedgeController != null) {
            wedgeController.addTelemetry(telemetry);
        }
    }
}