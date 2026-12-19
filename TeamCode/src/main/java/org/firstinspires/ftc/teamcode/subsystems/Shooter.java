package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.util.FlyWheel;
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
        PID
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
    public static final double HOOD_NEAR_REF_POS = 0.511;


    // --- HARDWARE & SUBCONTROLLERS ---

    private final DcMotorEx motor1;
    private final DcMotorEx motor2;

    public final FlyWheel flyWheel1;
    public final FlyWheel flyWheel2;

    private final Servo hood1;

    private Intake feeder;
    private Turret turret;


    // --- STATE VARIABLES ---

    // Subsystem states
    private ControlMode controlMode = ControlMode.PID;
    private ShooterState currentShooterState = ShooterState.ON;

    // Motor & PID targets
    private double shooter1Power = 0.0;
    private double shooter2Power = 0.0;
    private double shooter1TargetRPM = 2200.0;
    private double shooter2TargetRPM = 2200.0;
    private double forwardRPM = 2200.0;

    // Hood servo state
    private double targetHoodPosition = 0.493;


    // --- CONSTRUCTORS ---

    /**
     * Constructs the Shooter subsystem with default Intake and Turret instances.
     * @param robot The initialized RobotHardware instance.
     */
    public Shooter(RobotHardware robot) {
        this(robot, new Intake(robot), new Turret(robot));
    }

    /**
     * Constructs the Shooter subsystem with a shared Intake instance and default Turret.
     * @param robot The initialized RobotHardware instance.
     * @param intake The shared Intake subsystem instance.
     */
    public Shooter(RobotHardware robot, Intake intake) {
        this(robot, intake, new Turret(robot));
    }

    /**
     * Constructs the Shooter subsystem with shared Intake and Turret instances.
     * @param robot The initialized RobotHardware instance.
     * @param intake The shared Intake subsystem instance.
     * @param turret The shared Turret subsystem instance.
     */
    public Shooter(RobotHardware robot, Intake intake, Turret turret) {
        this.motor1 = robot.shooterMotor1;
        this.motor2 = robot.shooterMotor2;
        this.feeder = intake;
        this.turret = turret;

        if (this.motor1 != null) {
            this.motor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            this.motor1.setDirection(DcMotorSimple.Direction.FORWARD);
            this.motor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        if (this.motor2 != null) {
            this.motor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            this.motor2.setDirection(DcMotorSimple.Direction.REVERSE);
            this.motor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        this.flyWheel1 = new FlyWheel(motor1, FlyWheel.FlyWheelNum.ONE);
        this.flyWheel2 = new FlyWheel(motor2, FlyWheel.FlyWheelNum.TWO);

        this.hood1 = robot.hoodServo;
    }


    // --- SUBSYSTEM LIFECYCLE & UPDATE METHODS ---

    /**
     * Periodic update method. Executes flywheel control and continuously updates hood servo position based on turret angle.
     */
    public void update() {
        if (currentShooterState == ShooterState.ON) {
            if (controlMode == ControlMode.PID) {
                if (flyWheel1 != null) {
                    flyWheel1.setRPM(shooter1TargetRPM);
                    flyWheel1.update();
                }
                if (flyWheel2 != null) {
                    flyWheel2.setRPM(shooter2TargetRPM);
                    flyWheel2.update();
                }
            } else {
                if (motor1 != null) motor1.setPower(shooter1Power);
                if (motor2 != null) motor2.setPower(shooter2Power);
            }
        } else {
            stop();
        }

        // Continuously update hood position output to account for live turret rotation
        applyHoodPosition();
    }

    /**
     * Stops all shooter motors and resets power and RPM setpoints to zero.
     */
    public void stop() {
        shooter1Power = 0.0;
        shooter2Power = 0.0;
        shooter1TargetRPM = 0.0;
        shooter2TargetRPM = 0.0;
        if (motor1 != null) motor1.setPower(0.0);
        if (motor2 != null) motor2.setPower(0.0);
        if (flyWheel1 != null) flyWheel1.stop();
        if (flyWheel2 != null) flyWheel2.stop();
    }


    // --- STATE & GET STATE METHODS ---

    public void setShooterState(ShooterState state) {
        this.currentShooterState = state;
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
        if (feeder != null) {
            feeder.shoot(shoot);
        }
    }

    public ShooterState getShooterState() {
        return currentShooterState;
    }

    public void setControlMode(ControlMode mode) {
        this.controlMode = mode;
        if (mode == ControlMode.POWER) {
            if (flyWheel1 != null) {
                flyWheel1.setControlMode(FlyWheel.ControlMode.MANUAL);
                flyWheel1.setRPM(0);
            }
            if (flyWheel2 != null) {
                flyWheel2.setControlMode(FlyWheel.ControlMode.MANUAL);
                flyWheel2.setRPM(0);
            }
        } else {
            if (flyWheel1 != null) flyWheel1.setControlMode(FlyWheel.ControlMode.PID);
            if (flyWheel2 != null) flyWheel2.setControlMode(FlyWheel.ControlMode.PID);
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
        if (flyWheel1 != null) flyWheel1.setRPM(this.shooter1TargetRPM);
    }

    public void setShooter2TargetRPM(double rpm) {
        this.shooter2TargetRPM = Range.clip(rpm, -MAX_TARGET_RPM, MAX_TARGET_RPM);
        if (flyWheel2 != null) flyWheel2.setRPM(this.shooter2TargetRPM);
    }

    public void setTargetRPMs(double rpm1, double rpm2) {
        setShooter1TargetRPM(rpm1);
        setShooter2TargetRPM(rpm2);
    }

    public double getShooter1TargetRPM() {
        return shooter1TargetRPM;
    }

    public double getShooter2TargetRPM() {
        return shooter2TargetRPM;
    }

    public void setForwardRPM(double rpm) {
        this.forwardRPM = rpm;
    }

    public double getForwardRPM() {
        return forwardRPM;
    }

    // --- HOOD STATE & NON-CONCENTRIC TURRET DISTANCE ADJUSTMENT ---

    /**
     * Calculates the adjusted hood position taking into account non-concentric turret distance offset.
     * @param baseTargetPos Base setpoint requested for far position.
     * @return Adjusted position clamped between 0.0 and 1.0.
     */
    public double calculateAdjustedHoodPosition(double baseTargetPos) {
        double clippedBase = Range.clip(baseTargetPos, 0.0, 1.0);
        if (turret == null) {
            return clippedBase;
        }

        double turretAngleDeg = turret.getTurretAngleDeg();
        double normDist = TurretDistance.normalizedDistance(turretAngleDeg);

        double minNorm = TurretDistance.MIN_DISTANCE / TurretDistance.MAX_DISTANCE;
        double nearness = Range.clip((1.0 - normDist) / (1.0 - minNorm), 0.0, 1.0);

        double hoodOffset = nearness * (HOOD_NEAR_REF_POS - HOOD_FAR_REF_POS);

//        System.out.printf(Locale.US, "ALEJANDRO clippedBase:%.3f turretAngleDeg:%.3f normDist:%.3f minNorm:%.3f nearness:%.3f hoodOffset:%.3f adjus:%.3f %n",
//                clippedBase,turretAngleDeg,normDist,minNorm,nearness,hoodOffset,Range.clip(clippedBase + hoodOffset, 0.0, 0.7));

        return Range.clip(clippedBase + hoodOffset, 0.0, 0.7);
    }

    private void applyHoodPosition() {
        double adjustedPos = calculateAdjustedHoodPosition(targetHoodPosition);
        if (hood1 != null) {
            hood1.setPosition(adjustedPos);
        }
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


    // --- TESTING, DIAGNOSTICS & TELEMETRY METHODS ---

    // Direct power testing
    public void setShooter1Power(double power) {
        this.shooter1Power = Range.clip(power, -1.0, 1.0);
    }

    public void setShooter2Power(double power) {
        this.shooter2Power = Range.clip(power, -1.0, 1.0);
    }

    public void setPowers(double shooter1Power, double shooter2Power) {
        setShooter1Power(shooter1Power);
        setShooter2Power(shooter2Power);
    }

    public void setForwardPower(double power) {
        setShooter1Power(power);
        setShooter2Power(power);
    }

    public void incrementShooter1Power(double increment) {
        setShooter1Power(shooter1Power + increment);
    }

    public void incrementShooter2Power(double increment) {
        setShooter2Power(shooter2Power + increment);
    }

    public double getShooter1Power() {
        return shooter1Power;
    }

    public double getShooter2Power() {
        return shooter2Power;
    }

    // Motor & PID tuning getters
    public DcMotorEx getMotor1() {
        return motor1;
    }

    public DcMotorEx getMotor2() {
        return motor2;
    }

    public void incrementP(double delta, int activeMotorIndex) {
        if (activeMotorIndex == 2 || activeMotorIndex < 0) if (flyWheel1 != null) flyWheel1.incrementP(delta);
        if (activeMotorIndex == 3 || activeMotorIndex < 0) if (flyWheel2 != null) flyWheel2.incrementP(delta);
    }

    public void incrementI(double delta, int activeMotorIndex) {
        if (activeMotorIndex == 2 || activeMotorIndex < 0) if (flyWheel1 != null) flyWheel1.incrementI(delta);
        if (activeMotorIndex == 3 || activeMotorIndex < 0) if (flyWheel2 != null) flyWheel2.incrementI(delta);
    }

    public void incrementD(double delta, int activeMotorIndex) {
        if (activeMotorIndex == 2 || activeMotorIndex < 0) if (flyWheel1 != null) flyWheel1.incrementD(delta);
        if (activeMotorIndex == 3 || activeMotorIndex < 0) if (flyWheel2 != null) flyWheel2.incrementD(delta);
    }

    public void incrementF(double delta, int activeMotorIndex) {
        if (activeMotorIndex == 2 || activeMotorIndex < 0) if (flyWheel1 != null) flyWheel1.incrementF(delta);
        if (activeMotorIndex == 3 || activeMotorIndex < 0) if (flyWheel2 != null) flyWheel2.incrementF(delta);
    }

    public PIDFCoefficients getShooter1PIDFCoefficients() {
        return (flyWheel1 != null) ? new PIDFCoefficients(flyWheel1.getkP(), flyWheel1.getkI(), flyWheel1.getkD(), flyWheel1.getkF()) : new PIDFCoefficients();
    }

    public PIDFCoefficients getShooter2PIDFCoefficients() {
        return (flyWheel2 != null) ? new PIDFCoefficients(flyWheel2.getkP(), flyWheel2.getkI(), flyWheel2.getkD(), flyWheel2.getkF()) : new PIDFCoefficients();
    }

    public double getShooter1RPM() {
        if (motor1 == null) return 0.0;
        return (motor1.getVelocity() * 60.0) / TICKS_PER_REVOLUTION;
    }

    public double getShooter2RPM() {
        if (motor2 == null) return 0.0;
        return (motor2.getVelocity() * 60.0) / TICKS_PER_REVOLUTION;
    }

    public double getShooter1CurrentAmps() {
        return (motor1 != null) ? motor1.getCurrent(CurrentUnit.AMPS) : 0.0;
    }

    public double getShooter2CurrentAmps() {
        return (motor2 != null) ? motor2.getCurrent(CurrentUnit.AMPS) : 0.0;
    }

    public double getShooter1Velocity() {
        return (motor1 != null) ? motor1.getVelocity() : 0.0;
    }

    public double getShooter2Velocity() {
        return (motor2 != null) ? motor2.getVelocity() : 0.0;
    }

    public int getShooter1EncoderPosition() {
        return (motor1 != null) ? motor1.getCurrentPosition() : 0;
    }

    public int getShooter2EncoderPosition() {
        return (motor2 != null) ? motor2.getCurrentPosition() : 0;
    }

    // Debug toggles & telemetry
    public void setDebug(boolean enable) {
        if (flyWheel1 != null) flyWheel1.setDebug(enable);
        if (flyWheel2 != null) flyWheel2.setDebug(enable);
    }

    public boolean isDebugEnabled() {
        return (flyWheel1 != null && flyWheel1.isDebugEnabled()) || (flyWheel2 != null && flyWheel2.isDebugEnabled());
    }

    public void addDebugTelemetry(Telemetry telemetry) {
        telemetry.addLine("\n=== SHOOTER SUBSYSTEM DIAGNOSTICS ===");
        telemetry.addData("Shooter Control Mode", controlMode);

        if (controlMode == ControlMode.POWER) {
            telemetry.addData("Shooter Motor 1", motor1 != null ? "CONNECTED" : "NOT FOUND");
            telemetry.addData("  > Power", "%.2f", shooter1Power);
            telemetry.addData("  > RPM / Velocity", "%.0f RPM (%.1f t/s)", getShooter1RPM(), getShooter1Velocity());
            telemetry.addData("  > Encoder Ticks", getShooter1EncoderPosition());
            telemetry.addData("  > Current Draw", "%.2f A", getShooter1CurrentAmps());

            telemetry.addData("Shooter Motor 2", motor2 != null ? "CONNECTED" : "NOT FOUND");
            telemetry.addData("  > Power", "%.2f", shooter2Power);
            telemetry.addData("  > RPM / Velocity", "%.0f RPM (%.1f t/s)", getShooter2RPM(), getShooter2Velocity());
            telemetry.addData("  > Encoder Ticks", getShooter2EncoderPosition());
            telemetry.addData("  > Current Draw", "%.2f A", getShooter2CurrentAmps());
        } else {
            telemetry.addLine("\n--- SHOOTER 1 PID TUNING ---");
            telemetry.addData("Shooter 1 RPM", "Target: %.0f | Actual: %.0f (Error: %.0f)",
                    shooter1TargetRPM, getShooter1RPM(), shooter1TargetRPM - getShooter1RPM());
            if (flyWheel1 != null) {
                telemetry.addData("Shooter 1 PIDF", "P: %.5f | I: %.5f | D: %.5f | F: %.5f",
                        flyWheel1.getkP(), flyWheel1.getkI(), flyWheel1.getkD(), flyWheel1.getkF());
            }
            telemetry.addData("Shooter 1 Current", "%.2f A (Vel: %.1f t/s)", getShooter1CurrentAmps(), getShooter1Velocity());

            telemetry.addLine("\n--- SHOOTER 2 PID TUNING ---");
            telemetry.addData("Shooter 2 RPM", "Target: %.0f | Actual: %.0f (Error: %.0f)",
                    shooter2TargetRPM, getShooter2RPM(), shooter2TargetRPM - getShooter2RPM());
            if (flyWheel2 != null) {
                telemetry.addData("Shooter 2 PIDF", "P: %.5f | I: %.5f | D: %.5f | F: %.5f",
                        flyWheel2.getkP(), flyWheel2.getkI(), flyWheel2.getkD(), flyWheel2.getkF());
            }
            telemetry.addData("Shooter 2 Current", "%.2f A (Vel: %.1f t/s)", getShooter2CurrentAmps(), getShooter2Velocity());
        }

        telemetry.addLine("\n--- HOOD SERVO ---");
        telemetry.addData("Hood Servo Status", hood1 != null ? "CONNECTED" : "NOT FOUND");
        telemetry.addData("Target Hood Position", "%.3f", getTargetHoodPosition());
        telemetry.addData("Adjusted Hood Position", "%.3f", getHoodPosition());
        if (turret != null) {
            double angle = turret.getTurretAngleDeg();
            double norm = TurretDistance.normalizedDistance(angle);
            telemetry.addData("Turret Angle Deg", "%.1f°", angle);
            telemetry.addData("Turret Norm Distance", "%.4f", norm);
        }
    }
}
