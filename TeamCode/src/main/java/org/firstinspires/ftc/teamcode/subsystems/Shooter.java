package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FlyWheel;
import org.firstinspires.ftc.teamcode.util.SmallChangeFilter;
import org.firstinspires.ftc.teamcode.util.TurretDistance;

import java.util.Locale;

/**
 * The Shooter subsystem manages the dual shooter motors and hood positioning.
 * Hood positioning is dynamically adjusted based on turret angle and non-concentric TurretDistance.
 */
public class Shooter {

    // --- ENUMS & CONSTANTS ---

    /**
     * Enumeration representing the control mode for the shooter motors.
     */
    public enum ControlMode {
        POWER,
        PID,
        AUTO_POLLEN,
        AUTO_NECTAR
    }

    /**
     * Enumeration representing the active state of the shooter subsystem.
     */
    public enum ShooterState {
        ON,
        OFF
    }

    // Mechanical constants
    private static final double TICKS_PER_REVOLUTION = 28.0; // Shooter motors
    private static final double MAX_TARGET_RPM = 6000.0;

    // Hood position calibration constants for non-concentric turret distance correction
    public static final double HOOD_FAR_REF_POS = 0.493;
    public static final double HOOD_NEAR_REF_POS = 0.451;

    // --- Reference Distance & Calibration Constants (Tunable) ---
    private static final double DIST_NEAR = 15.0;
    private static final double DIST_MID = 37.5;
    private static final double DIST_FAR = 60.0;

    // Pollen (Small balls) reference points
    private static final double POLLEN_NEAR_RPM = 2800.0;
    private static final double POLLEN_NEAR_HOOD = 0.451;
    private static final double POLLEN_MID_RPM = 3300.0;
    private static final double POLLEN_MID_HOOD = 0.436;
    private static final double POLLEN_FAR_RPM = 3800.0;
    private static final double POLLEN_FAR_HOOD = 0.436;

    // Nectar (Bigger balls) reference points
    private static final double NECTAR_NEAR_RPM = 2800.0;
    private static final double NECTAR_NEAR_HOOD = 0.42;
    private static final double NECTAR_MID_RPM = 3500.0;
    private static final double NECTAR_MID_HOOD = 0.46;
    private static final double NECTAR_FAR_RPM = 4200.0;
    private static final double NECTAR_FAR_HOOD = 0.51;

    // Tolerances
    private static final double RPM_TOLERANCE = 50.0;
    private static final double HOOD_TOLERANCE = 0.001;
    private static final double HOOD_MIN_CHANGE = 0.0005; // About the smallest step the hub can send to the servo
    private static final double STOP_RESEND_MS = 500.0; // While OFF, repeat the stop this often, in case the hub lost it


    // --- HARDWARE & SUBCONTROLLERS ---

    private final DcMotorEx motor1;
    private final DcMotorEx motor2;

    public final FlyWheel flyWheel1;
    public final FlyWheel flyWheel2;

    private final Servo hood;

    private Intake feeder;
    private Turret turret;


    // --- STATE VARIABLES ---

    // Subsystem states
    private ControlMode controlMode = ControlMode.PID;
    private ShooterState currentShooterState = ShooterState.ON;
    private Alliance.Color autoAlliance = Alliance.Color.BLUE;

    // Motor & PID targets
    private double shooter1Power = 0.0;
    private double shooter2Power = 0.0;
    private double shooter1TargetRPM = 3500.0;
    private double shooter2TargetRPM = 3500.0;

    // Hood servo state
    private double targetHoodPosition = 0.493;
    private final SmallChangeFilter hoodFilter = new SmallChangeFilter(HOOD_MIN_CHANGE);

    // Stop tracking, so the motors are not told to stop on every loop while OFF
    private boolean motorsStopped = false;
    private final ElapsedTime stopTimer = new ElapsedTime();


    // --- CONSTRUCTOR ---

    /**
     * Constructs the Shooter subsystem without Intake and Turret dependencies.
     * @param robot The initialized RobotHardware instance.
     */
    public Shooter(RobotHardware robot) {
        this.motor1 = robot.shooterMotor1;
        this.motor2 = robot.shooterMotor2;
        this.feeder = null;
        this.turret = null;

        this.motor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        this.motor1.setDirection(DcMotorSimple.Direction.FORWARD);
        this.motor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        this.motor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        this.motor2.setDirection(DcMotorSimple.Direction.REVERSE);
        this.motor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        this.flyWheel1 = new FlyWheel(motor1, FlyWheel.FlyWheelNum.ONE);
        this.flyWheel2 = new FlyWheel(motor2, FlyWheel.FlyWheelNum.TWO);

        this.hood = robot.hoodServo;
    }


    // --- SUBSYSTEM LIFECYCLE & UPDATE METHODS ---

    /**
     * Periodic update method with shared Intake, Turret, and Drivetrain parameters.
     */
    public void update(Intake intake, Turret turret, Drivetrain drivetrain) {
        this.feeder = intake;
        this.turret = turret;

        // Only while ON: otherwise the motors get a speed command and a stop on every loop
        if (currentShooterState == ShooterState.ON
                && (controlMode == ControlMode.AUTO_POLLEN || controlMode == ControlMode.AUTO_NECTAR)) {
            double distance = drivetrain.getDistanceFromHive(autoAlliance);
            interpolateAndApplyAutoShot(distance, controlMode == ControlMode.AUTO_POLLEN);
        }

        if (currentShooterState == ShooterState.ON) {
            motorsStopped = false;
            if (controlMode == ControlMode.PID || controlMode == ControlMode.AUTO_POLLEN || controlMode == ControlMode.AUTO_NECTAR) {
                flyWheel1.update();
                flyWheel2.update();
            } else {
                motor1.setPower(shooter1Power);
                motor2.setPower(shooter2Power);
            }
        } else if (needsStop()) {
            stop();
        }

        // Continuously update hood position output to account for live turret rotation
        applyHoodPosition();
    }

    private void interpolateAndApplyAutoShot(double distance, boolean isPollen) {
        double rpm1, rpm2, rpm3;
        double hood1, hood2, hood3;

        if (isPollen) {
            rpm1 = POLLEN_NEAR_RPM; hood1 = POLLEN_NEAR_HOOD;
            rpm2 = POLLEN_MID_RPM; hood2 = POLLEN_MID_HOOD;
            rpm3 = POLLEN_FAR_RPM; hood3 = POLLEN_FAR_HOOD;
        } else {
            rpm1 = NECTAR_NEAR_RPM; hood1 = NECTAR_NEAR_HOOD;
            rpm2 = NECTAR_MID_RPM; hood2 = NECTAR_MID_HOOD;
            rpm3 = NECTAR_FAR_RPM; hood3 = NECTAR_FAR_HOOD;
        }

        double targetRPM;
        double targetHood;

        if (distance <= DIST_NEAR) {
            targetRPM = rpm1;
            targetHood = hood1;
        } else if (distance <= DIST_MID) {
            double t = (distance - DIST_NEAR) / (DIST_MID - DIST_NEAR);
            targetRPM = rpm1 + t * (rpm2 - rpm1);
            targetHood = hood1 + t * (hood2 - hood1);
        } else if (distance <= DIST_FAR) {
            double t = (distance - DIST_MID) / (DIST_FAR - DIST_MID);
            targetRPM = rpm2 + t * (rpm3 - rpm2);
            targetHood = hood2 + t * (hood3 - hood2);
        } else {
            targetRPM = rpm3;
            targetHood = hood3;
        }

        // Apply with tolerances (50 RPM, 0.001 hood)
        if (Math.abs(targetRPM - shooter1TargetRPM) > RPM_TOLERANCE || Math.abs(targetRPM - shooter2TargetRPM) > RPM_TOLERANCE) {
            setTargetRPMs(targetRPM, targetRPM);
        }

        if (Math.abs(targetHood - targetHoodPosition) > HOOD_TOLERANCE) {
            setHoodPosition(targetHood);
        }
    }

    /**
     * While OFF, checks if the motors must be told to stop: they were just running, something
     * gave them a new speed or power, or it is time to repeat the stop.
     */
    private boolean needsStop() {
        return !motorsStopped
                || flyWheel1.getTargetRPM() != 0.0 || flyWheel2.getTargetRPM() != 0.0
                || shooter1Power != 0.0 || shooter2Power != 0.0
                || stopTimer.milliseconds() >= STOP_RESEND_MS;
    }

    /**
     * Stops all shooter motors and resets power and RPM setpoints to zero.
     */
    public void stop() {
        shooter1Power = 0.0;
        shooter2Power = 0.0;
        shooter1TargetRPM = 0.0;
        shooter2TargetRPM = 0.0;
        motor1.setPower(0.0);
        motor2.setPower(0.0);
        flyWheel1.stop();
        flyWheel2.stop();
        motorsStopped = true;
        stopTimer.reset();
    }


    // --- STATE & GET STATE METHODS ---

    public void setShooterState(ShooterState state) {
        this.currentShooterState = state;
    }

    /**
     * Sets which alliance's hive the auto shot modes measure distance to.
     * Does not change the control mode, so it does not spin up the flywheels.
     */
    public void setAlliance(Alliance.Color alliance) {
        this.autoAlliance = alliance;
    }

    public Alliance.Color getAlliance() {
        return autoAlliance;
    }

    public void setShootPollen(Alliance.Color alliance) {
        this.controlMode = ControlMode.AUTO_POLLEN;
        this.autoAlliance = alliance;
    }

    public void setShootNectar(Alliance.Color alliance) {
        this.controlMode = ControlMode.AUTO_NECTAR;
        this.autoAlliance = alliance;
    }

    public void setFeeder(Intake feeder) {
        this.feeder = feeder;
    }

    public void setTurret(Turret turret) {
        this.turret = turret;
    }

    public Turret getTurret() {
        return turret;
    }

    public void shoot(boolean shoot) {
        feeder.shoot(shoot);
    }

    public ShooterState getShooterState() {
        return currentShooterState;
    }

    public void setControlMode(ControlMode mode) {
        this.controlMode = mode;
        if (mode == ControlMode.POWER) {
            flyWheel1.setControlMode(FlyWheel.ControlMode.MANUAL);
            flyWheel1.setRPM(0);
            flyWheel2.setControlMode(FlyWheel.ControlMode.MANUAL);
            flyWheel2.setRPM(0);
        } else {
            flyWheel1.setControlMode(FlyWheel.ControlMode.PID);
            flyWheel2.setControlMode(FlyWheel.ControlMode.PID);
        }
    }

    public ControlMode getControlMode() {
        return controlMode;
    }

    public void toggleControlMode() {
        setControlMode(controlMode == ControlMode.PID ? ControlMode.POWER : ControlMode.PID);
    }

    // RPM target state
    public void setShooter1TargetRPM(double rpm) {
        this.shooter1TargetRPM = Range.clip(rpm, -MAX_TARGET_RPM, MAX_TARGET_RPM);
        flyWheel1.setRPM(this.shooter1TargetRPM);
    }

    public void setShooter2TargetRPM(double rpm) {
        this.shooter2TargetRPM = Range.clip(rpm, -MAX_TARGET_RPM, MAX_TARGET_RPM);
        flyWheel2.setRPM(this.shooter2TargetRPM);
    }

    public void setTargetRPMs(double rpm1, double rpm2) {
        setShooter1TargetRPM(rpm1);
        setShooter2TargetRPM(rpm2);
    }

    public void incrementTargetRPM(double delta) {
        setTargetRPMs(shooter1TargetRPM + delta, shooter2TargetRPM + delta);
    }

    public double getShooter1TargetRPM() {
        return shooter1TargetRPM;
    }

    public double getShooter2TargetRPM() {
        return shooter2TargetRPM;
    }

    // --- HOOD STATE & NON-CONCENTRIC TURRET DISTANCE ADJUSTMENT ---

    /**
     * Calculates the adjusted hood position taking into account non-concentric turret distance offset.
     * @param baseTargetPos Base setpoint requested for far position.
     * @return Adjusted position clamped between 0.0 and 1.0.
     */
    public double calculateAdjustedHoodPosition(double baseTargetPos) {
        double clippedBase = Range.clip(baseTargetPos, 0.0, 1.0);
        double turretAngleDeg = turret.getTurretAngleDeg();
        double normDist = TurretDistance.normalizedDistance(turretAngleDeg);

        double minNorm = TurretDistance.MIN_DISTANCE / TurretDistance.MAX_DISTANCE;
        double nearness = Range.clip((1.0 - normDist) / (1.0 - minNorm), 0.0, 1.0);

        double hoodOffset = nearness * (HOOD_NEAR_REF_POS - HOOD_FAR_REF_POS);

        return Range.clip(clippedBase + hoodOffset, 0.0, 0.7);
    }

    private void applyHoodPosition() {
        double adjustedPos = calculateAdjustedHoodPosition(targetHoodPosition);
        hood.setPosition(hoodFilter.apply(adjustedPos));
    }

    public void setHoodPosition(double targetPosition) {
        this.targetHoodPosition = Range.clip(targetPosition, 0.0, 1.0);
        applyHoodPosition();
    }

    public void incrementHoodPosition(double delta) {
        setHoodPosition(targetHoodPosition + delta);
    }

    public double getTargetHoodPosition() {
        return targetHoodPosition;
    }

    public double getHoodPosition() {
        return calculateAdjustedHoodPosition(targetHoodPosition);
    }


    // --- TELEMETRY & DEBUGGING ---

    public void setDebug(boolean enable) {
        if (enable) {
            flyWheel1.setDebug(true);
            flyWheel2.setDebug(true);
        } else {
            flyWheel1.setDebug(false);
            flyWheel2.setDebug(false);
        }
    }

    // Diagnostics Telemetry
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addLine("=== SHOOTER SUBSYSTEM DIAGNOSTICS ===");
        telemetry.addData("Shooter Control Mode", controlMode);
        telemetry.addData("Shooter State", currentShooterState);
        telemetry.addData("Shooter 1 Target RPM", "%.0f", shooter1TargetRPM);
        telemetry.addData("Shooter 1 Actual RPM", "%.0f", flyWheel1.getCurrentRPM());
        telemetry.addData("Shooter 2 Target RPM", "%.0f", shooter2TargetRPM);
        telemetry.addData("Shooter 2 Actual RPM", "%.0f", flyWheel2.getCurrentRPM());
        telemetry.addData("Target Hood Position", "%.3f", targetHoodPosition);
        telemetry.addData("Adjusted Hood Position", "%.3f", getHoodPosition());
    }

    public void setShooter1Power(double power) {
        this.shooter1Power = Range.clip(power, -1.0, 1.0);
        if (motor1 != null) motor1.setPower(this.shooter1Power);
    }

    public void setShooter2Power(double power) {
        this.shooter2Power = Range.clip(power, -1.0, 1.0);
        if (motor2 != null) motor2.setPower(this.shooter2Power);
    }

    public double getShooter1RPM() {
        return flyWheel1 != null ? flyWheel1.getCurrentRPM() : 0.0;
    }

    public double getShooter2RPM() {
        return flyWheel2 != null ? flyWheel2.getCurrentRPM() : 0.0;
    }

    public boolean isDebugEnabled() {
        return flyWheel1 != null && flyWheel1.isDebugEnabled();
    }

    public void setShooterTargetRPM(double rpm) {
        setTargetRPMs(rpm, rpm);
    }

    public void incrementP(double delta, int motorIndex) {
        if (motorIndex == 2 && flyWheel1 != null) flyWheel1.incrementP(delta);
        if (motorIndex == 3 && flyWheel2 != null) flyWheel2.incrementP(delta);
    }

    public void incrementI(double delta, int motorIndex) {
        if (motorIndex == 2 && flyWheel1 != null) flyWheel1.incrementI(delta);
        if (motorIndex == 3 && flyWheel2 != null) flyWheel2.incrementI(delta);
    }

    public void incrementD(double delta, int motorIndex) {
        if (motorIndex == 2 && flyWheel1 != null) flyWheel1.incrementD(delta);
        if (motorIndex == 3 && flyWheel2 != null) flyWheel2.incrementD(delta);
    }

    public void incrementF(double delta, int motorIndex) {
        if (motorIndex == 2 && flyWheel1 != null) flyWheel1.incrementF(delta);
        if (motorIndex == 3 && flyWheel2 != null) flyWheel2.incrementF(delta);
    }

    public void addDebugTelemetry(Telemetry telemetry) {
        addTelemetry(telemetry);
    }
}
