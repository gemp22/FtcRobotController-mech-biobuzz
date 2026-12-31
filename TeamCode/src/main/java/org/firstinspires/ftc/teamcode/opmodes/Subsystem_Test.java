package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.MovingStatistics;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.FlowerWedge;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.firstinspires.ftc.teamcode.util.Alliance;

import java.util.List;
import java.util.Locale;

/**
 * Subsystem Diagnostic & Testing Manager.
 * Select a subsystem test variant using D-Pad UP/DOWN during init_loop().
 * Press START on the Driver Station to run the active test mode.
 */
@Utility(name = "Subsystem Test")
public class Subsystem_Test extends OpMode {

    // =========================================================================
    // CONSTANTS & CONFIGURATION
    // =========================================================================



    private static final double INTAKE_SPEED_INCREMENT = 0.05;
    private static final double SHOOTER_RPM_INCREMENT = 100.0;

    private static final double P_INCREMENT = 0.0001;
    private static final double I_INCREMENT = 0.0001;
    private static final double D_INCREMENT = 0.0001;
    private static final double F_INCREMENT = 0.01;

    private static final double P_INCREMENT_INTERNAL = 0.5;
    private static final double I_INCREMENT_INTERNAL = 0.2;
    private static final double D_INCREMENT_INTERNAL = 0.1;
    private static final double F_INCREMENT_INTERNAL = 0.1;

    private static final double WEDGE_P_INCREMENT = 0.00001;
    private static final double WEDGE_I_INCREMENT = 0.0001;
    private static final double WEDGE_D_INCREMENT = 0.000001;
    private static final double WEDGE_F_INCREMENT = 0.001;

    // Turret test mode
    private static final int TURRET_FINE_STEP = 5;      // ticks
    private static final int TURRET_COARSE_STEP = 25;   // ticks
    private static final double TURRET_POWER_INCREMENT = 0.02;
    private static final double TURRET_MIN_POWER_INCREMENT = 0.01;
    private static final double TURRET_JOG_SCALE_INCREMENT = 0.05;

    // Turret PIDF increments (much smaller than the shooter's)
    private static final double TURRET_P_INCREMENT = 0.000001;
    private static final double TURRET_I_INCREMENT = 0.00002;
    private static final double TURRET_D_INCREMENT = 0.000001;
    private static final double TURRET_F_INCREMENT = 0.001;

    // 0 = INTAKE MOTOR, 1 = FEEDER MOTOR, 2 = SHOOTER MOTOR 1, 3 = SHOOTER MOTOR 2, 4 = FLOWER WEDGE LIFT, 5 = TURRET SERVO, 6 = HOOD SERVO
    private static final String[] MOTOR_NAMES = {
            "INTAKE MOTOR",
            "FEEDER MOTOR",
            "SHOOTER MOTOR 1",
            "SHOOTER MOTOR 2",
            "FLOWER WEDGE LIFT",
            "TURRET SERVO",
            "HOOD SERVO"
    };

    // Subsystem Test Routines (0=A, 1=B, 2=C, 3=D, 4=E, 5=F, 6=G, 7=H, 8=I)
    private static final String[] VARIANT_LABELS = {"A", "B", "C", "D", "E", "F", "G", "H", "I"};
    private static final String[] TEST_TITLES = {
            "Full Bot",
            "Intake",
            "Drivetrain",
            "Shooter",
            "Turret",
            "Servos",
            "Sensors",
            "Hood",
            "Vision Tracking"
    };

    private static final String[] INTAKE_MOTOR_NAMES = {
            "INTAKE MOTOR",
            "FEEDER MOTOR"
    };

    // =========================================================================
    // SUBSYSTEMS & HARDWARE
    // =========================================================================

    private RobotHardware robot;
    private Drivetrain drivetrain;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;

    // Vision & AprilTag tracking state
    private AprilTagProcessor aprilTagProcessor;
    private VisionPortal visionPortal;
    private boolean isLimelightTrackingMode = false;

    // =========================================================================
    // STATE VARIABLES
    // =========================================================================

    // Test selection index
    private int selectedTestIndex = 0;
    private boolean isDrivetrainEnabled = true;

    // Debugging state
    private boolean isIntakeDebugEnabled = false;

    // 4-Motor Power & PID Test State
    private int activeMotorIndex = 0;
    private double motorDirectionMultiplier = 1.0;

    private double intakeTestSpeed = 0.0;
    private double feederTestSpeed = 0.2;
    private double shooter1TestSpeed = 0.0;
    private double shooter2TestSpeed = 0.0;

    private double intakeTestRPM = 0.0;
    private double feederTestRPM = 0.0;
    private double shooter1TestRPM = 0.0;
    private double shooter2TestRPM = 0.0;

    // Turret test mode state
    private double turretTestPower = 0.0;
    private double turretJogScale = 0.25;

    // Hood test mode state
    private double hoodTestPosition = 0.0;
    private double hoodStepSize = 0.05;
    private boolean isHoodFineStep = false;

    // Performance diagnostics
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final MovingStatistics loopTimes = new MovingStatistics(100);

    // =========================================================================
    // OPMODE LIFECYCLE
    // =========================================================================

    @Override
    public void init() {
        telemetry.addData("Status", "Initializing Subsystem Tester...");

        robot = new RobotHardware();
        robot.init(hardwareMap);

        drivetrain = new Drivetrain(robot);
        intake = new Intake(robot);
        intake.enableCameraSensing(true); // The test screens show what the camera sees
        turret = new Turret(robot);
        shooter = new Shooter(robot);

        try {
            aprilTagProcessor = new AprilTagProcessor.Builder().build();
            WebcamName webcamName = hardwareMap.get(WebcamName.class, "Webcam 1");
            visionPortal = new VisionPortal.Builder()
                    .setCamera(webcamName)
                    .addProcessor(aprilTagProcessor)
                    .build();
        } catch (Exception e) {
            System.err.println("VisionPortal / Webcam 1 init notice: " + e.getMessage());
        }

        drivetrain.resetOdometry();
        selectedTestIndex = 0;

        telemetry.addData("Status", "Ready. Select Subsystem Routine...");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        for (LynxModule module : robot.allHubs) {
            module.clearBulkCache();
        }

        // Subsystem routine selection (D-Pad UP / DOWN)
        if (gamepad1.dpadDownWasPressed()) {
            selectedTestIndex = (selectedTestIndex + 1) % VARIANT_LABELS.length;
        }
        if (gamepad1.dpadUpWasPressed()) {
            selectedTestIndex = (selectedTestIndex + VARIANT_LABELS.length - 1) % VARIANT_LABELS.length;
        }

        displayMenuUI();
    }

    @Override
    public void start() {
        intake.stop();
//        turret.startOdoTracking();
//        turret.setAllianceToTrack(Alliance.Color.BLUE);

        if (shooter != null) shooter.stop();

        System.out.printf("SUBSYSTEM TEST START: Variant=%s, Title=%s%n",
                VARIANT_LABELS[selectedTestIndex], TEST_TITLES[selectedTestIndex]);

        if (selectedTestIndex == 4) {
            turretTestPower = 0.0;
        }
        if (selectedTestIndex == 7 && shooter != null) {
            hoodTestPosition = shooter.getHoodPosition();
        }

        intake.setIntakePosition(Intake.IntakePosition.LOW);
        shooter.update(intake, turret, drivetrain);

        telemetry.clearAll();
    }

    @Override
    public void loop() {
        for (LynxModule module : robot.allHubs) {
            module.clearBulkCache();
        }

        loopTimer.reset();

        handleRoutineSwitching();

        telemetry.addLine(String.format("=== RUNNING TEST %s: %s ===",
                VARIANT_LABELS[selectedTestIndex], TEST_TITLES[selectedTestIndex].toUpperCase(Locale.US)));
        telemetry.addLine("------------------------------------------");

        switch (selectedTestIndex) {
            case 0: // Variant A: Full Bot
                runFullBotTest();
                break;
            case 1: // Variant B: Intake Only
                runIntakeTest();
                break;
            case 2: // Variant C: Drivetrain
                runDrivetrainTest();
                break;
            case 3: // Variant D: Shooter
                runShooterTest();
                break;
            case 4: // Variant E: Turret
                runTurretTest();
                break;
            case 5: // Variant F: Servos
                runServoTest();
                break;
            case 6: // Variant G: Sensors
                runSensorTest();
                break;
            case 7: // Variant H: Hood
                runHoodTest();
                break;
            case 8: // Variant I: Vision Tracking
                runVisionTrackingTest();
                break;
        }

        drivetrain.update();
        intake.update();
        if (shooter != null) shooter.update(intake, turret, drivetrain);
        if (turret != null) turret.update(drivetrain);

        updateTelemetry();

        loopTimes.add(loopTimer.nanoseconds());
    }

    private void handleRoutineSwitching() {
        if (gamepad2.leftStickButtonWasPressed()) {
            switchRoutine(selectedTestIndex + 1);
        }

        boolean g1BackHold = gamepad1.back;
        boolean g2BackHold = gamepad2.back;

        if (g1BackHold || g2BackHold) {
            if (gamepad1.dpadUpWasPressed() || gamepad2.dpadUpWasPressed()) {
                switchRoutine(selectedTestIndex - 1);
            } else if (gamepad1.dpadDownWasPressed() || gamepad2.dpadDownWasPressed()) {
                switchRoutine(selectedTestIndex + 1);
            }
        }
    }

    private void switchRoutine(int newIndex) {
        int targetIndex = (newIndex % VARIANT_LABELS.length + VARIANT_LABELS.length) % VARIANT_LABELS.length;
        if (targetIndex == selectedTestIndex) return;

        selectedTestIndex = targetIndex;

        intake.stop();
        drivetrain.stop();
        if (shooter != null) shooter.stop();
        if (turret != null) {
            turret.setPower(0.0);
            turretTestPower = 0.0;
        }

        intakeTestSpeed = 0.0;
        feederTestSpeed = 0.0;
        intakeTestRPM = 0.0;
        feederTestRPM = 0.0;
        shooter1TestSpeed = 0.0;
        shooter2TestSpeed = 0.0;
        shooter1TestRPM = 0.0;
        shooter2TestRPM = 0.0;

        if (selectedTestIndex == 7 && shooter != null) {
            hoodTestPosition = shooter.getHoodPosition();
        }

        telemetry.clearAll();
    }

    @Override
    public void stop() {
        intake.closeDebug();
        if (shooter != null) shooter.setDebug(false);
        if (visionPortal != null) visionPortal.close();

        intake.stop();
        drivetrain.stop();
        if (shooter != null) shooter.stop();
        if (turret != null) turret.stop();
    }

    // =========================================================================
    // MENU & UI MANAGEMENT
    // =========================================================================

    private void displayMenuUI() {
        telemetry.addLine("=== SUBSYSTEM TEST SELECTION ===");
        telemetry.addData("Selected Variant", VARIANT_LABELS[selectedTestIndex]);
        telemetry.addData("Selected Test", TEST_TITLES[selectedTestIndex]);

        telemetry.addLine("\n=== SUBSYSTEM SELECTION (D-Pad) ===");

        for (int idx = 0; idx < VARIANT_LABELS.length; idx++) {
            printVariantLine(VARIANT_LABELS[idx], TEST_TITLES[idx], idx);
        }

        telemetry.update();
    }

    private void printVariantLine(String label, String title, int index) {
        String prefix = (selectedTestIndex == index) ? " > [*] " : "    [  ] ";
        telemetry.addLine(prefix + label + ": " + title);
    }

    private void updateTelemetry() {
        telemetry.addData("Active Subsystem", TEST_TITLES[selectedTestIndex]);
        telemetry.addData("Loop (Hz)", "%.1f", 1 / (loopTimes.getMean() / 1e9));
        telemetry.update();
    }

    private void displayControlsTelemetry() {
        telemetry.addLine("\n=== GAMEPAD 1 (DRIVER CONTROLS) ===");
        telemetry.addLine("  Left Stick: Drive / Strafe | Right Stick: Turn");
        telemetry.addLine("  L/R Bumpers: Cycle Active Selection (" + MOTOR_NAMES[activeMotorIndex] + ")");
        telemetry.addLine("  D-Pad U/D: Adj Speed/RPM/Pos | D-Pad R/L: Zero/Rev (Fine Hood +/- 0.01)");
        telemetry.addLine("  A Button: Toggle Direction Swap (Multiplier: " + (motorDirectionMultiplier > 0 ? "1.0" : "-1.0") + ")");
        if (activeMotorIndex == 6) {
            telemetry.addLine("  B / Y / A: Hood Presets (CLOSE: 0.50 / MID: 0.44 / FAR: 0.38)");
        } else {
            telemetry.addLine("  B / X / Y: Deploy Intake Servo Presets (LOW / UP / MID)");
        }
        telemetry.addLine("  Right Trigger: Hold to SHOOT (overrides beam break feeder stop)");
        telemetry.addLine("  START: Toggle Drivetrain Active | BACK: Toggle Subsystem Debug");

        telemetry.addLine("\n=== GAMEPAD 2 (OPERATOR / TUNER CONTROLS) ===");
        telemetry.addLine("  L3 (Click) or BACK + D-Pad U/D: Cycle Test Routines");
        telemetry.addLine("  L/R Bumpers: Cycle Active Selection (" + MOTOR_NAMES[activeMotorIndex] + ")");
        telemetry.addLine("  R-Stick Click / START: Toggle Subsystem Mode (POWER <-> PID)");

        FlowerWedge wedge = (intake != null) ? intake.getWedgeController() : null;
        if (activeMotorIndex == 4 && wedge != null) {
            telemetry.addLine("  PID TUNING [LIFT]: DPAD U/D: P | DPAD R/L: I | B/A: D | Y/X: F");
        } else if ((activeMotorIndex == 0 || activeMotorIndex == 1) && intake != null && intake.getIntakeControlMode() == Intake.ControlMode.PID) {
            telemetry.addLine("  PID TUNING [INTAKE/FEEDER]: DPAD U/D: P | DPAD R/L: I | B/A: D | Y/X: F");
        } else if (shooter != null && shooter.getControlMode() == Shooter.ControlMode.PID) {
            telemetry.addLine("  PID TUNING [SHOOTER]: DPAD U/D: P | DPAD R/L: I | B/A: D | Y/X: F");
        }

        telemetry.addLine("  Left Stick Y: Flower Wedge Manual Power");
        telemetry.addLine("  Hold L-Trigger / L-Bumper: Bypass Lift Limit Switch & 0 Boundary");
        if (activeMotorIndex == 6) {
            telemetry.addLine("  Right Stick Y: Direct Hood Position Adjust | D-Pad L/R: Fine +/- 0.01");
            telemetry.addLine("  B / Y / X / A: Hood Presets (CLOSE: 0.50 / MAX: 1.00 / MID: 0.44 / FAR: 0.38)");
        } else {
            telemetry.addLine("  Right Stick Y: Move Intake Servo Position Ticks");
            telemetry.addLine("  Y / A Buttons: Step Intake Servo Position (+/- 0.05)");
        }
    }

    private void displayTurretControlsTelemetry() {
        telemetry.addLine("\n=== GAMEPAD 1 (DRIVER CONTROLS) ===");
        telemetry.addLine("  Left Stick X: Jog Turret (x jog scale) | Release = hold position");
        telemetry.addLine("  L3 / R3: Jog scale -/+ " + TURRET_JOG_SCALE_INCREMENT);
        telemetry.addLine("  D-Pad U/D: Coarse Step Target (+/- " + TURRET_COARSE_STEP + " ticks)");
        telemetry.addLine("  D-Pad R/L: Fine Step Target (+/- " + TURRET_FINE_STEP + " ticks)");
        telemetry.addLine("  X / B: Fine Step (-/+ " + TURRET_FINE_STEP + " ticks) | A / Y: Coarse Step (-/+ " + TURRET_COARSE_STEP + " ticks)");
        telemetry.addLine("  BACK: Target 0 Ticks | START: Flip Servo Direction Inversion");

        telemetry.addLine("\n=== GAMEPAD 2 (OPERATOR / TUNER CONTROLS) ===");
        telemetry.addLine("  PRESETS: B: 0° (Center) | Y: -90° (Left) | A: +90° (Right) | X: 180° (Back)");
        telemetry.addLine("  PID TUNING: DPAD U/D: P (+/-) | DPAD R/L: I (+/-) | B/A: D (+/-) | Y/X: F (+/-)");
        telemetry.addLine("  L/R Bumpers: Min Deadband Power -/+ " + TURRET_MIN_POWER_INCREMENT);
        telemetry.addLine("  BACK: Re-Zero Encoder Offset | START: Flip Encoder Inversion");
    }

    // =========================================================================
    // 4-MOTOR INDEPENDENT POWER & PID CONTROLLER
    // =========================================================================

    private void handle4MotorPowerControl() {
        // Cycle Active Motor/Actuator Selection (Bumpers on Gamepad 1 or Gamepad 2)
        if (gamepad1.rightBumperWasPressed()) {
            activeMotorIndex = (activeMotorIndex + 1) % MOTOR_NAMES.length;
        }
        if (gamepad1.leftBumperWasPressed()) {
            activeMotorIndex = (activeMotorIndex + MOTOR_NAMES.length - 1) % MOTOR_NAMES.length;
        }

        // Toggle Control Mode (Gamepad 2 Right-Stick Click or Gamepad 2 Start)
        if (gamepad2.right_stick_button || gamepad2.startWasPressed()) {
            if ((activeMotorIndex == 0) && intake != null) {
                intake.toggleIntakeControlMode();
            } else if ((activeMotorIndex == 1) && intake != null) {
                intake.toggleFeederControlMode();
            } else if (shooter != null) {
                shooter.toggleControlMode();
            }
        }

        // Toggle direction multiplier using Gamepad 1 A button (when not tuning PID)
        if (gamepad1.aWasPressed() &&
                (intake == null || intake.getIntakeControlMode() != Intake.ControlMode.PID || (activeMotorIndex != 0 && activeMotorIndex != 1)) &&
                (shooter == null || shooter.getControlMode() != Shooter.ControlMode.PID)) {
            motorDirectionMultiplier *= -1.0;
        }

        // Power or Target RPM/Position adjustments for active motor
        if (gamepad1.dpadUpWasPressed()) {
            adjustActiveMotorSpeed(INTAKE_SPEED_INCREMENT);
        }
        if (gamepad1.dpadDownWasPressed()) {
            adjustActiveMotorSpeed(-INTAKE_SPEED_INCREMENT);
        }
        if (gamepad1.dpadRightWasPressed()) {
            if (activeMotorIndex == 6 && shooter != null) {
                shooter.incrementHoodPosition(0.001);
            } else {
                setActiveMotorSpeed(0.0);
            }
        }
        if (gamepad1.dpadLeftWasPressed()) {
            if (activeMotorIndex == 6 && shooter != null) {
                shooter.incrementHoodPosition(-0.001);
            } else {
                setActiveMotorSpeed(-1.0 * motorDirectionMultiplier);
            }
        }

        // Live PID tuning on Controller 2
        handlePidTuning();

        // Safety Range Clipping
        intakeTestSpeed = Range.clip(intakeTestSpeed, -1.0, 1.0);
        feederTestSpeed = Range.clip(feederTestSpeed, -1.0, 1.0);
        shooter1TestSpeed = Range.clip(shooter1TestSpeed, -1.0, 1.0);
        shooter2TestSpeed = Range.clip(shooter2TestSpeed, -1.0, 1.0);

        // Apply control commands to all motors
        if (intake != null) {
            if (intake.getIntakeControlMode() == Intake.ControlMode.PID) {
                intake.setIntakeTargetRPM(intakeTestRPM);
            } else {
                intake.setIntakePower(intakeTestSpeed);
            }
            if (intake.getFeederControlMode() == Intake.ControlMode.PID) {
                intake.setFeederTargetRPM(feederTestRPM);
            } else {
                intake.setFeederPower(feederTestSpeed);
            }
        }

        if (shooter != null) {
            if (shooter.getControlMode() == Shooter.ControlMode.PID) {
                shooter.setShooter1TargetRPM(shooter1TestRPM);
                shooter.setShooter2TargetRPM(shooter2TestRPM);
            } else {
                shooter.setShooter1Power(shooter1TestSpeed);
                shooter.setShooter2Power(shooter2TestSpeed);
            }
        }
    }

    private void handlePidTuning() {
        FlowerWedge wedge = (intake != null) ? intake.getWedgeController() : null;

        if (activeMotorIndex == 4 && wedge != null) {
            // Tune Flower Wedge Lift PIDF on Controller 2
            if (gamepad2.dpadUpWasPressed()) wedge.incrementP(WEDGE_P_INCREMENT);
            if (gamepad2.dpadDownWasPressed()) wedge.incrementP(-WEDGE_P_INCREMENT);
            if (gamepad2.dpadRightWasPressed()) wedge.incrementI(WEDGE_I_INCREMENT);
            if (gamepad2.dpadLeftWasPressed()) wedge.incrementI(-WEDGE_I_INCREMENT);

            if (gamepad2.bWasPressed()) wedge.incrementD(WEDGE_D_INCREMENT);
            if (gamepad2.aWasPressed()) wedge.incrementD(-WEDGE_D_INCREMENT);
            if (gamepad2.yWasPressed()) wedge.incrementF(WEDGE_F_INCREMENT);
            if (gamepad2.xWasPressed()) wedge.incrementF(-WEDGE_F_INCREMENT);
        } else if (activeMotorIndex == 5 && turret != null) {
            // Tune Turret Servo PIDF on Controller 2
            if (gamepad2.dpadUpWasPressed()) turret.incrementP(TURRET_P_INCREMENT);
            if (gamepad2.dpadDownWasPressed()) turret.incrementP(-TURRET_P_INCREMENT);
            if (gamepad2.dpadRightWasPressed()) turret.incrementI(TURRET_I_INCREMENT);
            if (gamepad2.dpadLeftWasPressed()) turret.incrementI(-TURRET_I_INCREMENT);

            if (gamepad2.bWasPressed()) turret.incrementD(TURRET_D_INCREMENT);
            if (gamepad2.aWasPressed()) turret.incrementD(-TURRET_D_INCREMENT);
            if (gamepad2.yWasPressed()) turret.incrementF(TURRET_F_INCREMENT);
            if (gamepad2.xWasPressed()) turret.incrementF(-TURRET_F_INCREMENT);
        } else if ((activeMotorIndex == 0 && intake != null && intake.getIntakeControlMode() == Intake.ControlMode.PID)) {
            if (gamepad2.dpadUpWasPressed()) intake.incrementP(P_INCREMENT_INTERNAL, activeMotorIndex);
            if (gamepad2.dpadDownWasPressed()) intake.incrementP(-P_INCREMENT_INTERNAL, activeMotorIndex);
            if (gamepad2.dpadRightWasPressed()) intake.incrementI(I_INCREMENT_INTERNAL, activeMotorIndex);
            if (gamepad2.dpadLeftWasPressed()) intake.incrementI(-I_INCREMENT_INTERNAL, activeMotorIndex);

            if (gamepad2.bWasPressed()) intake.incrementD(D_INCREMENT_INTERNAL, activeMotorIndex);
            if (gamepad2.aWasPressed()) intake.incrementD(-D_INCREMENT_INTERNAL, activeMotorIndex);
            if (gamepad2.yWasPressed()) intake.incrementF(F_INCREMENT_INTERNAL, activeMotorIndex);
            if (gamepad2.xWasPressed()) intake.incrementF(-F_INCREMENT_INTERNAL, activeMotorIndex);
        } else if (activeMotorIndex == 1 && intake != null && intake.getFeederControlMode() == Intake.ControlMode.PID) {
            if (gamepad2.dpadUpWasPressed()) intake.incrementP(P_INCREMENT_INTERNAL, activeMotorIndex);
            if (gamepad2.dpadDownWasPressed()) intake.incrementP(-P_INCREMENT_INTERNAL, activeMotorIndex);
            if (gamepad2.dpadRightWasPressed()) intake.incrementI(I_INCREMENT_INTERNAL, activeMotorIndex);
            if (gamepad2.dpadLeftWasPressed()) intake.incrementI(-I_INCREMENT_INTERNAL, activeMotorIndex);

            if (gamepad2.bWasPressed()) intake.incrementD(D_INCREMENT_INTERNAL, activeMotorIndex);
            if (gamepad2.aWasPressed()) intake.incrementD(-D_INCREMENT_INTERNAL, activeMotorIndex);
            if (gamepad2.yWasPressed()) intake.incrementF(F_INCREMENT_INTERNAL, activeMotorIndex);
            if (gamepad2.xWasPressed()) intake.incrementF(-F_INCREMENT_INTERNAL, activeMotorIndex);
        }
        else if (shooter != null && shooter.getControlMode() == Shooter.ControlMode.PID) {
            if (gamepad2.dpadUpWasPressed()) shooter.incrementP(P_INCREMENT_INTERNAL, activeMotorIndex);
            if (gamepad2.dpadDownWasPressed()) shooter.incrementP(-P_INCREMENT_INTERNAL, activeMotorIndex);
            if (gamepad2.dpadRightWasPressed()) shooter.incrementI(I_INCREMENT_INTERNAL, activeMotorIndex);
            if (gamepad2.dpadLeftWasPressed()) shooter.incrementI(-I_INCREMENT_INTERNAL, activeMotorIndex);

            if (gamepad2.bWasPressed()) shooter.incrementD(D_INCREMENT_INTERNAL, activeMotorIndex);
            if (gamepad2.aWasPressed()) shooter.incrementD(-D_INCREMENT_INTERNAL, activeMotorIndex);
            if (gamepad2.yWasPressed()) shooter.incrementF(F_INCREMENT_INTERNAL, activeMotorIndex);
            if (gamepad2.xWasPressed()) shooter.incrementF(-F_INCREMENT_INTERNAL, activeMotorIndex);
        }
    }

    private void adjustActiveMotorSpeed(double delta) {
        FlowerWedge wedge = (intake != null) ? intake.getWedgeController() : null;
        if (activeMotorIndex == 4 && wedge != null) {
            int posDelta = (delta > 0) ? 50 : -50;
            wedge.setTargetPosition(wedge.getTargetPosition() + posDelta);
        } else if (activeMotorIndex == 5 && turret != null) {
            int posDelta = (delta > 0) ? TURRET_COARSE_STEP : -TURRET_COARSE_STEP;
            turret.setTargetPosition(turret.getTargetPosition() + posDelta);
        } else if (activeMotorIndex == 6 && shooter != null) {
            double step = (delta > 0) ? 0.05 : -0.05;
            shooter.incrementHoodPosition(step);
        } else if (intake != null && intake.getIntakeControlMode() == Intake.ControlMode.PID && (activeMotorIndex == 0)) {
            double rpmDelta = (delta > 0) ? SHOOTER_RPM_INCREMENT : -SHOOTER_RPM_INCREMENT;
            if (activeMotorIndex == 0) intakeTestRPM = Range.clip(intakeTestRPM + rpmDelta, -6000.0, 6000.0);
            intake.setIntakeTargetRPM(intakeTestRPM);
        } else if (intake != null && intake.getFeederControlMode() == Intake.ControlMode.PID && (activeMotorIndex == 1)) {
            double rpmDelta = (delta > 0) ? SHOOTER_RPM_INCREMENT : -SHOOTER_RPM_INCREMENT;
            if (activeMotorIndex == 1) feederTestRPM = Range.clip(feederTestRPM + rpmDelta, -6000.0, 6000.0);
            intake.setFeederTargetRPM(feederTestRPM);
        }
        else if (shooter != null && shooter.getControlMode() == Shooter.ControlMode.PID && (activeMotorIndex == 2 || activeMotorIndex == 3)) {
            double rpmDelta = (delta > 0) ? SHOOTER_RPM_INCREMENT : -SHOOTER_RPM_INCREMENT;
            if (activeMotorIndex == 2) shooter1TestRPM = Range.clip(shooter1TestRPM + rpmDelta, -6000.0, 6000.0);
            if (activeMotorIndex == 3) shooter2TestRPM = Range.clip(shooter2TestRPM + rpmDelta, -6000.0, 6000.0);
            shooter.setShooter1TargetRPM(shooter1TestRPM);
            shooter.setShooter2TargetRPM(shooter2TestRPM);
        } else {
            switch (activeMotorIndex) {
                case 0: intakeTestSpeed += delta; break;
                case 1: feederTestSpeed += delta; break;
                case 2: shooter1TestSpeed += delta; break;
                case 3: shooter2TestSpeed += delta; break;
            }
        }
    }

    private void setActiveMotorSpeed(double speed) {
        FlowerWedge wedge = (intake != null) ? intake.getWedgeController() : null;
        if (activeMotorIndex == 4 && wedge != null) {
            if (speed == 0.0) {
                wedge.setTargetPosition(FlowerWedge.MIN_HEIGHT);
            }
        } else if (activeMotorIndex == 5 && turret != null) {
            if (speed == 0.0) {
                turret.setTargetPosition(0);
            }
        } else if (activeMotorIndex == 6 && shooter != null) {
            if (speed == 0.0) {
                shooter.setHoodPosition(0.0);
            }
        } else if (intake != null && intake.getIntakeControlMode() == Intake.ControlMode.PID && (activeMotorIndex == 0)) {
            double rpm = speed * 6000.0;
            if (activeMotorIndex == 0) intakeTestRPM = rpm;
            intake.setIntakeTargetRPM(intakeTestRPM);
        } else if (intake != null && intake.getFeederControlMode() == Intake.ControlMode.PID && (activeMotorIndex == 0 || activeMotorIndex == 1)) {
            double rpm = speed * 6000.0;
            if (activeMotorIndex == 1) feederTestRPM = rpm;
            intake.setFeederTargetRPM(feederTestRPM);
        } else if (shooter != null && shooter.getControlMode() == Shooter.ControlMode.PID && (activeMotorIndex == 2 || activeMotorIndex == 3)) {
            double rpm = speed * 6000.0;
            if (activeMotorIndex == 2) shooter1TestRPM = rpm;
            if (activeMotorIndex == 3) shooter2TestRPM = rpm;
            shooter.setShooter1TargetRPM(shooter1TestRPM);
            shooter.setShooter2TargetRPM(shooter2TestRPM);
        } else {
            switch (activeMotorIndex) {
                case 0: intakeTestSpeed = speed; break;
                case 1: feederTestSpeed = speed; break;
                case 2: shooter1TestSpeed = speed; break;
                case 3: shooter2TestSpeed = speed; break;
            }
        }
    }

    // =========================================================================
    // SUBSYSTEM SPECIFIC TEST ROUTINES
    // =========================================================================

    // -------------------------------------------------------------------------
    // DRIVETRAIN TEST
    // -------------------------------------------------------------------------

    private void runDrivetrainTest() {
        double leftPower = -gamepad1.left_stick_y;
        double rightPower = -gamepad1.right_stick_y;

        drivetrain.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x * 1.1, -gamepad1.right_stick_x);

        telemetry.addLine("Controls: Left Y -> Left Side | Right Y -> Right Side");
        telemetry.addData("Left Power", String.format(Locale.US, "%.2f", leftPower));
        telemetry.addData("Right Power", String.format(Locale.US, "%.2f", rightPower));
    }











    // -------------------------------------------------------------------------
    // FULL BOT TEST
    // -------------------------------------------------------------------------

    private void runFullBotTest() {
        if (isDrivetrainEnabled) {
            drivetrain.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x * 1.1, -gamepad1.right_stick_x);
        }
        if (gamepad1.startWasPressed()) {
            isDrivetrainEnabled = !isDrivetrainEnabled;
        }

        // Trigger Shooting mode (Right Trigger on Gamepad 1 or 2)
        boolean isShooting = (gamepad1.right_trigger > 0.3);
        if (shooter != null) {
            shooter.shoot(isShooting);
        }

        // Toggle Subsystem Debug Mode (Gamepad 1 Back or Gamepad 2 Back)
        if (gamepad1.backWasPressed() || gamepad2.backWasPressed()) {
            isIntakeDebugEnabled = !isIntakeDebugEnabled;
            intake.setDebug(isIntakeDebugEnabled);
            if (shooter != null) shooter.setDebug(isIntakeDebugEnabled);
        }


        // Process 5-Actuator Power & PID Controls
        handle4MotorPowerControl();

        // Flower Wedge Lift Joystick Control & Position Adjustments (Gamepad 2)
        FlowerWedge wedge = intake.getWedgeController();
        if (wedge != null) {
            // Bypass limit switch and 0-tick boundary when holding Gamepad 2 Left Trigger or Left Bumper
//            boolean bypassLimits = (gamepad2.left_trigger > 0.3) || gamepad2.left_bumper;
//            wedge.setLimitBypass(bypassLimits);

            double wedgeJoystick = -gamepad2.left_stick_y;
            wedge.setPower(wedgeJoystick);

            if (gamepad2.rightBumperWasPressed()) {
                wedge.setTargetPosition(16500);
            }
            if (gamepad2.rightTriggerWasPressed()) {
                wedge.setTargetPosition(0);
            }
        }

        // Servo Presets & Manual Adjustments (Hood, Turret, or Intake based on active selection)
        if (activeMotorIndex == 6 && shooter != null) {
            if (gamepad1.bWasPressed()) shooter.setHoodPosition(0.50); // HOOD_CLOSE
            if (gamepad1.yWasPressed()) shooter.setHoodPosition(0.44); // HOOD_MID
            if (gamepad1.aWasPressed()) shooter.setHoodPosition(0.38); // HOOD_FAR

            if (gamepad2.bWasPressed()) shooter.setHoodPosition(0.50); // HOOD_CLOSE
            if (gamepad2.yWasPressed()) shooter.setHoodPosition(1.00); // MAX
            if (gamepad2.xWasPressed()) shooter.setHoodPosition(0.44); // HOOD_MID
            if (gamepad2.aWasPressed()) shooter.setHoodPosition(0.38); // HOOD_FAR
            if (gamepad2.dpadRightWasPressed()) shooter.incrementHoodPosition(0.01);
            if (gamepad2.dpadLeftWasPressed()) shooter.incrementHoodPosition(-0.01);

            double hoodStick = -gamepad2.right_stick_y;
            if (Math.abs(hoodStick) > 0.05) {
                shooter.incrementHoodPosition(hoodStick * 0.005);
            }
        } else if (activeMotorIndex == 5 && turret != null) {
            handleTurretMotion();
        } else if (activeMotorIndex == 0 || activeMotorIndex == 1) {
            if (gamepad1.b) intake.setIntakePosition(Intake.IntakePosition.LOW);
            if (gamepad1.x) intake.setIntakePosition(Intake.IntakePosition.UP);
            if (gamepad1.y) intake.setIntakePosition(Intake.IntakePosition.MID);

            if (gamepad2.yWasPressed()) intake.incrementIntakePosition(0.05);
            if (gamepad2.aWasPressed()) intake.incrementIntakePosition(-0.05);

            double servoStick = -gamepad2.right_stick_y;
            if (Math.abs(servoStick) > 0.05) {
                intake.setIntakePositionTicks(servoStick);
            }
        }

        // Telemetry Reporting
        telemetry.addLine(String.format(">>> ACTIVE SELECTION: [ %s ] <<<", MOTOR_NAMES[activeMotorIndex]));
        telemetry.addData("Debug Mode (BACK)", isIntakeDebugEnabled ? "ENABLED" : "DISABLED (Press BACK)");

        if (isIntakeDebugEnabled) {
            intake.addDebugTelemetry(telemetry);

            if (shooter != null) {
                shooter.addDebugTelemetry(telemetry);
            }

            boolean plotActive = intake.isDebugEnabled() || (shooter != null && shooter.isDebugEnabled());
            telemetry.addData("UDP Debug Plotter", plotActive ? "ACTIVE (192.168.43.100:7778)" : "OFF");
        } else {
            telemetry.addLine("\n--- FULL BOT CONTROLS & STATUS ---");
            telemetry.addData("Active Selection", MOTOR_NAMES[activeMotorIndex]);
            telemetry.addData("Shooting Override (R-Trigger)", isShooting ? "ACTIVE (FEEDING)" : "OFF (Auto-Stop on Beam Break)");
            telemetry.addData("Direction Multiplier", motorDirectionMultiplier > 0 ? "NORMAL (1.0)" : "REVERSED (-1.0)");
            telemetry.addData("Intake Control Mode", intake.getIntakeControlMode());
            if (intake.getIntakeControlMode() == Intake.ControlMode.PID) {
                PIDFCoefficients intakeCoeffs = intake.getIntakePIDFCoefficients();
                PIDFCoefficients feederCoeffs = intake.getFeederPIDFCoefficients();
                telemetry.addData("Intake Target RPM", "%.0f (Actual: %.0f)", intakeTestRPM, intake.getIntakeRPM());
                telemetry.addData("Intake PID Values", "P:%.5f, I:%.5f, D:%.5f, F:%.5f",
                        intakeCoeffs.p, intakeCoeffs.i, intakeCoeffs.d, intakeCoeffs.f);
                telemetry.addData("Feeder Target RPM", "%.0f (Actual: %.0f)", feederTestRPM, intake.getFeederRPM());
                telemetry.addData("Feeder PID Values", "P:%.5f, I:%.5f, D:%.5f, F:%.5f",
                        feederCoeffs.p, feederCoeffs.i, feederCoeffs.d, feederCoeffs.f);
            } else {
                telemetry.addData("Intake Motor Power", "%.2f (RPM: %.0f)", intakeTestSpeed, intake.getIntakeRPM());
                telemetry.addData("Feeder Slow Speed (Intaking)", "%.2f (RPM: %.0f)", feederTestSpeed, intake.getFeederRPM());
            }
            telemetry.addData("Feeder Fast Speed (Shooting)", "%.2f", intake.getShootingFeederPower());

            if (shooter != null) {
                telemetry.addData("Shooter Control Mode", shooter.getControlMode());
                if (shooter.getControlMode() == Shooter.ControlMode.PID) {
                    telemetry.addData("Shooter 1 Target RPM", "%.0f (Actual: %.0f)", shooter1TestRPM, shooter.getShooter1RPM());
                    telemetry.addData("Shooter 1 PID Values", "P:%.5f, I:%.5f, D:%.5f, F:%.5f",
                            shooter.flyWheel1.getkP(), shooter.flyWheel1.getkI(), shooter.flyWheel1.getkD(), shooter.flyWheel1.getkF());
                    telemetry.addData("Shooter 2 Target RPM", "%.0f (Actual: %.0f)", shooter2TestRPM, shooter.getShooter2RPM());
                    telemetry.addData("Shooter 2 PID Values", "P:%.5f, I:%.5f, D:%.5f, F:%.5f",
                            shooter.flyWheel2.getkP(), shooter.flyWheel2.getkI(), shooter.flyWheel2.getkD(), shooter.flyWheel2.getkF());
                } else {
                    telemetry.addData("Shooter 1 Power", "%.2f (RPM: %.0f)", shooter1TestSpeed, shooter.getShooter1RPM());
                    telemetry.addData("Shooter 2 Power", "%.2f (RPM: %.0f)", shooter2TestSpeed, shooter.getShooter2RPM());
                }
            }

            telemetry.addData("Intake Servo Position", "%.3f", intake.getIntakePositionTicks());
            telemetry.addData("Intake Deploy Preset", intake.getIntakePosition());
            if (shooter != null) {
                telemetry.addData("Hood Servo Position", "%.5f", shooter.getHoodPosition());
                telemetry.addData("Target Hood Servo Position", "%.5f", shooter.getTargetHoodPosition());
            }
            telemetry.addData("Drivetrain Active", isDrivetrainEnabled);

            telemetry.addLine("\n--- BEAM BREAK SENSORS ---");
//            telemetry.addData("Beam 1 (Feeder 1)", intake.isBeam1Blocked() ? "BLOCKED" : "CLEAR");
//            telemetry.addData("Beam 2 (Feeder 2)", intake.isBeam2Blocked() ? "BLOCKED" : "CLEAR");
//            telemetry.addData("Beam 3", intake.isBeam3Blocked() ? "BLOCKED" : "CLEAR");
//            telemetry.addData("Beam 4", intake.isBeam4Blocked() ? "BLOCKED" : "CLEAR");
//            telemetry.addData("Beam 5", intake.isBeam5Blocked() ? "BLOCKED" : "CLEAR");
//            telemetry.addData("Beam 6", intake.isBeam6Blocked() ? "BLOCKED" : "CLEAR");
            telemetry.addData("Overall Beam Status", intake.topBeamBroken() ? "BLOCKED (FEEDER STOPPED)" : "CLEAR");

            telemetry.addLine("\n--- FLOWER WEDGE LIFT ---");
            if (wedge != null) {
//                telemetry.addData("Lift Mode", wedge.getLocalizationMode());
                telemetry.addData("Lift Current Pos", wedge.getLiftPosition());
                telemetry.addData("Lift Target Pos", wedge.getTargetPosition());
                telemetry.addData("Lift Bottom Limit", wedge.isBottomLimitPressed());
                telemetry.addData("Lift Top Limit", wedge.isTopLimitPressed());
            }

            if (turret != null) {
                turret.addTelemetry(telemetry);
            }
        }

        displayControlsTelemetry();
    }











    // -------------------------------------------------------------------------
    // INTAKE TEST
    // -------------------------------------------------------------------------

    private void runIntakeTest() {
        if (isDrivetrainEnabled) {
            drivetrain.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x * 1.1, -gamepad1.right_stick_x);
        }
        if (gamepad1.startWasPressed()) {
            isDrivetrainEnabled = !isDrivetrainEnabled;
        }

        // Cycle active intake motor selection (0 = INTAKE MOTOR, 1 = FEEDER MOTOR)
        if (gamepad1.rightBumperWasPressed()) {
            activeMotorIndex = (activeMotorIndex == 0) ? 1 : 0;
        }
        if (gamepad1.leftBumperWasPressed()) {
            activeMotorIndex = (activeMotorIndex == 0) ? 1 : 0;
        }

        // Toggle Control Mode (Gamepad 2 Right-Stick Click or Gamepad 2 Start)
        if (gamepad2.right_stick_button || gamepad2.startWasPressed()) {
            if (intake != null) {
                intake.toggleIntakeControlMode();
            }
        }

        // Toggle direction multiplier using Gamepad 1 A button (when not in PID mode)
        if (gamepad1.aWasPressed() && (intake == null || intake.getIntakeControlMode() != Intake.ControlMode.PID)) {
            motorDirectionMultiplier *= -1.0;
        }

        // Adjustments for selected intake/feeder motor
        if (gamepad1.dpadUpWasPressed()) {
            adjustActiveMotorSpeed(INTAKE_SPEED_INCREMENT);
        }
        if (gamepad1.dpadDownWasPressed()) {
            adjustActiveMotorSpeed(-INTAKE_SPEED_INCREMENT);
        }
        if (gamepad1.dpadRightWasPressed()) {
            setActiveMotorSpeed(0.0);
        }
        if (gamepad1.dpadLeftWasPressed()) {
            setActiveMotorSpeed(-1.0 * motorDirectionMultiplier);
        }

        // Live PID tuning on Controller 2
        handlePidTuning();

        // Range clipping
        intakeTestSpeed = Range.clip(intakeTestSpeed, -1.0, 1.0);
        feederTestSpeed = Range.clip(feederTestSpeed, -1.0, 1.0);

        // Apply commands
        if (intake != null) {
            if (intake.getIntakeControlMode() == Intake.ControlMode.PID) {
                intake.setIntakeTargetRPM(intakeTestRPM);
                intake.setFeederTargetRPM(feederTestRPM);
            } else {
                intake.setIntakePower(intakeTestSpeed);
                intake.setFeederPower(feederTestSpeed);
            }
        }

        // Intake Deployment Servo Presets
        if (gamepad1.b) intake.setIntakePosition(Intake.IntakePosition.LOW);
        if (gamepad1.x) intake.setIntakePosition(Intake.IntakePosition.UP);
        if (gamepad1.y) intake.setIntakePosition(Intake.IntakePosition.MID);

        // Gamepad 2 Right Stick Y: Move Intake Servo Position Ticks
        double servoStick = -gamepad2.right_stick_y;
        if (Math.abs(servoStick) > 0.05) {
            intake.setIntakePositionTicks(servoStick);
        }

        // Telemetry Reporting
        telemetry.addLine(String.format(">>> ACTIVE INTAKE SELECTION: [ %s ] <<<", (activeMotorIndex == 1 ? "FEEDER MOTOR" : "INTAKE MOTOR")));
        telemetry.addLine("\n--- INTAKE MOTORS ONLY ---");
        telemetry.addData("Intake Control Mode", intake.getIntakeControlMode());
        if (intake.getIntakeControlMode() == Intake.ControlMode.PID) {
            PIDFCoefficients intakeCoeffs2 = intake.getIntakePIDFCoefficients();
            PIDFCoefficients feederCoeffs2 = intake.getFeederPIDFCoefficients();
            telemetry.addData("Intake Target RPM", "%.0f (Actual: %.0f)", intakeTestRPM, intake.getIntakeRPM());
            telemetry.addData("Intake PID Values", "P:%.5f, I:%.5f, D:%.5f, F:%.5f",
                    intakeCoeffs2.p, intakeCoeffs2.i, intakeCoeffs2.d, intakeCoeffs2.f);
            telemetry.addData("Feeder Target RPM", "%.0f (Actual: %.0f)", feederTestRPM, intake.getFeederRPM());
            telemetry.addData("Feeder PID Values", "P:%.5f, I:%.5f, D:%.5f, F:%.5f",
                    feederCoeffs2.p, feederCoeffs2.i, feederCoeffs2.d, feederCoeffs2.f);
        } else {
            telemetry.addData("Intake Motor Power", "%.2f (RPM: %.0f)", intakeTestSpeed, intake.getIntakeRPM());
            telemetry.addData("Feeder Motor Power", "%.2f (RPM: %.0f)", feederTestSpeed, intake.getFeederRPM());
        }
        telemetry.addData("Intake Servo Position", "%.3f", intake.getIntakePositionTicks());
        telemetry.addData("Intake Deploy Preset", intake.getIntakePosition());
        telemetry.addData("Direction Multiplier", motorDirectionMultiplier > 0 ? "NORMAL (1.0)" : "REVERSED (-1.0)");
        telemetry.addData("Drivetrain Active", isDrivetrainEnabled);

        displayControlsTelemetry();
    }











    // -------------------------------------------------------------------------
    // SHOOTER TEST
    // -------------------------------------------------------------------------

    private void runShooterTest() {
        if (isDrivetrainEnabled) {
            drivetrain.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x * 1.1, -gamepad1.right_stick_x);
        }

        if (gamepad1.startWasPressed()) {
            isDrivetrainEnabled = !isDrivetrainEnabled;
        }

        // Trigger Shooting mode (Right Trigger on Gamepad 1 or 2)
        boolean isShooting = (gamepad1.right_trigger > 0.3);
        if (shooter != null) {
            shooter.shoot(isShooting);
        } else if (intake != null) {
            intake.shoot(isShooting);
        }

        handle4MotorPowerControl();

        telemetry.addLine(String.format(">>> ACTIVE SELECTION: [ %s ] <<<", MOTOR_NAMES[activeMotorIndex]));
        telemetry.addLine("\n--- 4-MOTOR INDEPENDENT POWER & PID CONTROLS ---");
        telemetry.addData("Shooting Override (R-Trigger)", isShooting ? "ACTIVE (FEEDING)" : "OFF (Auto-Stop on Beam Break)");

        if (shooter != null) {
            telemetry.addData("Shooter Control Mode", shooter.getControlMode());
        }

        telemetry.addData("Direction Multiplier", motorDirectionMultiplier > 0 ? "NORMAL (1.0)" : "REVERSED (-1.0)");

        if (shooter != null && shooter.getControlMode() == Shooter.ControlMode.PID) {
            shooter.addDebugTelemetry(telemetry);
        } else {
            telemetry.addData("Intake Motor Power", "%.2f (RPM: %.0f)", intakeTestSpeed, intake.getIntakeRPM());
            telemetry.addData("Feeder Motor Power", "%.2f (RPM: %.0f)", feederTestSpeed, intake.getFeederRPM());
            if (shooter != null) {
                telemetry.addData("Shooter Motor 1 Power", "%.2f (RPM: %.0f)", shooter1TestSpeed, shooter.getShooter1RPM());
                telemetry.addData("Shooter Motor 2 Power", "%.2f (RPM: %.0f)", shooter2TestSpeed, shooter.getShooter2RPM());
            }
        }
        telemetry.addData("Drivetrain Active", isDrivetrainEnabled);

        displayControlsTelemetry();
    }











    // -------------------------------------------------------------------------
    // TURRET TEST (turret only)
    // -------------------------------------------------------------------------

    private void runTurretTest() {
        if (turret == null) {
            telemetry.addLine("TURRET NOT INITIALIZED");
            return;
        }

        handleTurretMotion();
        handleTurretPidTuning();

        turret.addTelemetry(telemetry);
        telemetry.addData("Turret Mode", turret.isManualMode() ? "MANUAL POWER" : "PID HOLD/TARGET");
        telemetry.addData("Turret Test Power", "%.3f", turretTestPower);
        telemetry.addData("Turret Commanded Manual Power", "%.3f", turret.getManualPower());
        telemetry.addData("Turret Jog Scale", "%.2f", turretJogScale);
        telemetry.addData("Turret Steps", "fine=%d coarse=%d ticks", TURRET_FINE_STEP, TURRET_COARSE_STEP);
        telemetry.addData("Turret At Target", turret.atTarget());

        displayTurretControlsTelemetry();
    }

    private void handleTurretMotion() {
        // Jog speed scale (stick clicks)
        if (gamepad1.leftStickButtonWasPressed()) {
            turretJogScale = Range.clip(turretJogScale - TURRET_JOG_SCALE_INCREMENT, 0.05, 1.0);
        }
        if (gamepad1.rightStickButtonWasPressed()) {
            turretJogScale = Range.clip(turretJogScale + TURRET_JOG_SCALE_INCREMENT, 0.05, 1.0);
        }

        // Target Position Presets on Gamepad 2
        if (gamepad2.bWasPressed()) {
            turretTestPower = 0.0;
            turret.setTargetPosition(0); // Center / Forward
        }
        if (gamepad2.yWasPressed()) {
            turretTestPower = 0.0;
            turret.setTargetPosition((int) (-90.0 * 83.43)); // Left ~90 deg (-7508 ticks)
        }
        if (gamepad2.aWasPressed()) {
            turretTestPower = 0.0;
            turret.setTargetPosition((int) (90.0 * 83.43));  // Right ~90 deg (+7508 ticks)
        }
        if (gamepad2.xWasPressed()) {
            turretTestPower = 0.0;
            turret.setTargetPosition((int) (180.0 * 83.43)); // Back ~180 deg (+15017 ticks)
        }

        // Position Increments on Gamepad 1 (D-Pad & Buttons)
        // D-Pad U/D: Coarse step (+/- TURRET_COARSE_STEP)
        // D-Pad R/L: Fine step (+/- TURRET_FINE_STEP)
        // Buttons: X/B = fine (-/+), A/Y = coarse (-/+)
        int step = 0;
        if (gamepad1.dpadUpWasPressed()) step += TURRET_COARSE_STEP;
        if (gamepad1.dpadDownWasPressed()) step -= TURRET_COARSE_STEP;
        if (gamepad1.dpadRightWasPressed()) step += TURRET_FINE_STEP;
        if (gamepad1.dpadLeftWasPressed()) step -= TURRET_FINE_STEP;

        if (gamepad1.xWasPressed()) step -= TURRET_FINE_STEP;
        if (gamepad1.bWasPressed()) step += TURRET_FINE_STEP;
        if (gamepad1.aWasPressed()) step -= TURRET_COARSE_STEP;
        if (gamepad1.yWasPressed()) step += TURRET_COARSE_STEP;

        if (gamepad1.backWasPressed()) {
            turretTestPower = 0.0;
            turret.setTargetPosition(0);
        } else if (step != 0) {
            turretTestPower = 0.0;
            int base = (int) Math.round((turret.isManualMode() ? turret.getTurretPosition() : turret.getTargetPosition()) * 83.43);
            turret.setTargetPosition((base + step) / 83.43);
        }

        // Re-zero encoder at current position (Gamepad 2 BACK)
        if (gamepad2.backWasPressed()) {
            turretTestPower = 0.0;
            turret.resetEncoders();
            turret.holdPosition();
        }

        // Min power (deadband compensation) on Gamepad 2 bumpers
//        if (gamepad2.rightBumperWasPressed()) turret.incrementMinPower(TURRET_MIN_POWER_INCREMENT);
//        if (gamepad2.leftBumperWasPressed()) turret.incrementMinPower(-TURRET_MIN_POWER_INCREMENT);

        // Flip encoder direction (Gamepad 1 START / Gamepad 2 START)
        if (gamepad1.startWasPressed()) turret.setEncoderInverted(!turret.isEncoderInverted());
        if (gamepad2.startWasPressed()) turret.setEncoderInverted(!turret.isEncoderInverted());

        // Power control: stick jog overrides fixed test power; releasing holds position
        double stick = gamepad1.left_stick_x;
        if (Math.abs(stick) > 0.05) {
            turret.setManualPower(stick * turretJogScale);
        } else if (turretTestPower != 0.0) {
            turret.setManualPower(turretTestPower);
        } else {
            turret.setPower(0.0); // holds position if coming out of manual mode
        }
    }

    private void handleTurretPidTuning() {
        if (gamepad2.dpadUpWasPressed()) turret.incrementP(TURRET_P_INCREMENT);
        if (gamepad2.dpadDownWasPressed()) turret.incrementP(-TURRET_P_INCREMENT);
        if (gamepad2.dpadRightWasPressed()) turret.incrementI(TURRET_I_INCREMENT);
        if (gamepad2.dpadLeftWasPressed()) turret.incrementI(-TURRET_I_INCREMENT);
        if (gamepad2.rightBumperWasPressed()) turret.incrementD(TURRET_D_INCREMENT);
        if (gamepad2.rightTriggerWasPressed()) turret.incrementD(-TURRET_D_INCREMENT);
        if (gamepad2.leftBumperWasPressed()) turret.incrementF(TURRET_F_INCREMENT);
        if (gamepad2.leftTriggerWasPressed()) turret.incrementF(-TURRET_F_INCREMENT);
    }











    // -------------------------------------------------------------------------
    // SERVO TEST
    // -------------------------------------------------------------------------

    private void runServoTest() {
        // Presets
        if (gamepad1.b) intake.setIntakePosition(Intake.IntakePosition.LOW);
        if (gamepad1.x) intake.setIntakePosition(Intake.IntakePosition.UP);
        if (gamepad1.y) intake.setIntakePosition(Intake.IntakePosition.MID);

        // Step position +/- 0.05
        if (gamepad1.dpadUpWasPressed()) intake.incrementIntakePosition(0.05);
        if (gamepad1.dpadDownWasPressed()) intake.incrementIntakePosition(-0.05);

        // Hood Servo controls
        if (shooter != null) {
            if (gamepad1.leftBumperWasPressed()) shooter.incrementHoodPosition(-0.05);
            if (gamepad1.rightBumperWasPressed()) shooter.incrementHoodPosition(0.05);
        }

        // Fine continuous adjust with right stick Y
        double servoStick = -gamepad1.right_stick_y;
        if (Math.abs(servoStick) > 0.05) {
            intake.setIntakePositionTicks(servoStick);
        }

        // Turret servo manual power (CRServo) on left stick X
        if (turret != null) {
            turret.setManualPower(gamepad1.left_stick_x * 0.25);
        }

        telemetry.addLine("--- SERVO DIAGNOSTICS ---");
        telemetry.addData("Intake Servo Position", "%.3f", intake.getIntakePositionTicks());
        telemetry.addData("Intake Deploy Preset", intake.getIntakePosition());
        if (turret != null) {
            telemetry.addData("Turret Servo Power", "%.3f", turret.getManualPower());
        }
        if (shooter != null) {
            telemetry.addData("Hood Servo Position", "%.3f", shooter.getHoodPosition());
        }

        telemetry.addLine("\n=== CONTROLS (GAMEPAD 1) ===");
        telemetry.addLine("  B / X / Y: Intake preset LOW / UP / MID");
        telemetry.addLine("  D-Pad U/D: Intake servo +/- 0.05");
        telemetry.addLine("  L/R Bumpers: Hood servo +/- 0.05");
        telemetry.addLine("  Right Stick Y: Intake servo fine adjust");
        telemetry.addLine("  Left Stick X: Turret servo power (25% scale)");
    }

    // -------------------------------------------------------------------------
    // SENSOR TEST
    // -------------------------------------------------------------------------

    private void runSensorTest() {
        telemetry.addLine("--- LIVE SENSORS ---");

        telemetry.addLine("\n[BEAM BREAK SENSORS]");
//        telemetry.addData("Beam 1 (Feeder 1)", intake.isBeam1Blocked() ? "BLOCKED" : "CLEAR");
//        telemetry.addData("Beam 2 (Feeder 2)", intake.isBeam2Blocked() ? "BLOCKED" : "CLEAR");
//        telemetry.addData("Beam 3", intake.isBeam3Blocked() ? "BLOCKED" : "CLEAR");
//        telemetry.addData("Beam 4", intake.isBeam4Blocked() ? "BLOCKED" : "CLEAR");
//        telemetry.addData("Beam 5", intake.isBeam5Blocked() ? "BLOCKED" : "CLEAR");
//        telemetry.addData("Beam 6", intake.isBeam6Blocked() ? "BLOCKED" : "CLEAR");
        telemetry.addData("Overall Beam Status", intake.topBeamBroken() ? "BLOCKED (FEEDER STOPPED)" : "CLEAR");


        FlowerWedge wedge = intake.getWedgeController();
        if (wedge != null) {
            telemetry.addLine("\n[LIFT LIMITS]");
            telemetry.addData("Lift Position", wedge.getLiftPosition());
            telemetry.addData("Bottom Limit", wedge.isBottomLimitPressed());
            telemetry.addData("Top Limit", wedge.isTopLimitPressed());
        }

        telemetry.addLine("\n[ENCODERS / RPM]");
        telemetry.addData("Intake RPM", "%.0f", intake.getIntakeRPM());
        telemetry.addData("Feeder RPM", "%.0f", intake.getFeederRPM());
        if (shooter != null) {
            telemetry.addData("Shooter 1 RPM", "%.0f", shooter.getShooter1RPM());
            telemetry.addData("Shooter 2 RPM", "%.0f", shooter.getShooter2RPM());
            telemetry.addData("Hood Position", "%.3f", shooter.getHoodPosition());
        }
        if (turret != null) {
            telemetry.addData("Turret Raw Encoder", turret.getRawEncoderPosition());
        }
    }

    // -------------------------------------------------------------------------
    // HOOD TEST
    // -------------------------------------------------------------------------

    private void runHoodTest() {
        if (shooter == null) {
            telemetry.addLine("SHOOTER / HOOD SUBSYSTEM NOT INITIALIZED");
            return;
        }

        // Drive robot using Gamepad 1 left stick & right stick if drivetrain enabled
        if (isDrivetrainEnabled) {
            drivetrain.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x * 1.1, -gamepad1.right_stick_x);
        }

        if (gamepad1.startWasPressed()) {
            isDrivetrainEnabled = !isDrivetrainEnabled;
        }

        // Toggle Fine / Coarse Step size (Gamepad 1 X button)
        if (gamepad1.xWasPressed()) {
            isHoodFineStep = !isHoodFineStep;
            hoodStepSize = isHoodFineStep ? 0.01 : 0.05;
        }

        // Gamepad 1 D-Pad step adjustment
        if (gamepad1.dpadUpWasPressed()) {
            hoodTestPosition += hoodStepSize;
        }
        if (gamepad1.dpadDownWasPressed()) {
            hoodTestPosition -= hoodStepSize;
        }
        if (gamepad1.dpadRightWasPressed()) {
            hoodTestPosition += 0.01;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            hoodTestPosition -= 0.01;
        }

        // Gamepad 1 Preset Positions (CLOSE = 0.50, MID = 0.44, FAR = 0.38)
        if (gamepad1.bWasPressed()) {
            hoodTestPosition = 0.50; // HOOD_CLOSE
        }
        if (gamepad1.yWasPressed()) {
            hoodTestPosition = 0.44; // HOOD_MID
        }
        if (gamepad1.aWasPressed()) {
            hoodTestPosition = 0.38; // HOOD_FAR
        }
        if (gamepad1.backWasPressed()) {
            hoodTestPosition = 0.00; // Reset / MIN
        }

        // Gamepad 2 Controls & Presets
        if (gamepad2.bWasPressed()) hoodTestPosition = 0.50; // HOOD_CLOSE
        if (gamepad2.yWasPressed()) hoodTestPosition = 1.00; // MAX
        if (gamepad2.xWasPressed()) hoodTestPosition = 0.44; // HOOD_MID
        if (gamepad2.aWasPressed()) hoodTestPosition = 0.38; // HOOD_FAR
        if (gamepad2.dpadUpWasPressed()) hoodTestPosition += 0.01;
        if (gamepad2.dpadDownWasPressed()) hoodTestPosition -= 0.01;
        if (gamepad2.backWasPressed()) hoodTestPosition = 0.00;

        // Continuous analog adjustment via Right Stick Y on Gamepad 1 or 2
        double stick1 = -gamepad1.right_stick_y;
        double stick2 = -gamepad2.right_stick_y;
        if (Math.abs(stick1) > 0.05) {
            hoodTestPosition += stick1 * 0.005;
        } else if (Math.abs(stick2) > 0.05) {
            hoodTestPosition += stick2 * 0.005;
        }

        // Clip target position between 0.0 and 1.0
        hoodTestPosition = Range.clip(hoodTestPosition, 0.0, 1.0);

        // Apply position to hood servo
        shooter.setHoodPosition(hoodTestPosition);

        // Diagnostics & Telemetry
        telemetry.addLine("--- HOOD SUBSYSTEM DIAGNOSTICS ---");
        telemetry.addData("Hood Servo Device", (robot.hoodServo != null) ? "CONNECTED" : "NOT FOUND (NULL)");
        telemetry.addData("Commanded Target Pos", String.format(Locale.US, "%.3f", hoodTestPosition));
        telemetry.addData("Actual Servo Pos", String.format(Locale.US, "%.3f", shooter.getHoodPosition()));
        telemetry.addData("Target Servo Pos", String.format(Locale.US, "%.3f", shooter.getTargetHoodPosition()));
        telemetry.addData("Step Size Mode", "%s (Step: %.2f)", isHoodFineStep ? "FINE" : "COARSE", hoodStepSize);
        telemetry.addData("Ballistics Presets", "CLOSE: 0.50 | MID: 0.44 | FAR: 0.38");
        telemetry.addData("Drivetrain Active", isDrivetrainEnabled);

        displayHoodControlsTelemetry();
    }

    private void displayHoodControlsTelemetry() {
        telemetry.addLine("\n=== GAMEPAD 1 CONTROLS ===");
        telemetry.addLine("  Left Stick: Drive / Strafe | Right Stick: Turn");
        telemetry.addLine("  D-Pad U/D: Step Hood Pos +/- " + String.format(Locale.US, "%.2f", hoodStepSize));
        telemetry.addLine("  D-Pad R/L: Fine Step Hood Pos +/- 0.01");
        telemetry.addLine("  Right Stick Y: Continuous Hood Position Adjust");
        telemetry.addLine("  X Button: Toggle Step Mode (FINE 0.01 <-> COARSE 0.05)");
        telemetry.addLine("  A / B / Y Buttons: Set Hood FAR (0.38) / CLOSE (0.50) / MID (0.44)");
        telemetry.addLine("  BACK: Zero (0.00) | START: Toggle Drivetrain Active");

        telemetry.addLine("\n=== GAMEPAD 2 CONTROLS ===");
        telemetry.addLine("  A / X / B / Y Presets: FAR (0.38) / MID (0.44) / CLOSE (0.50) / MAX (1.00)");
        telemetry.addLine("  Right Stick Y: Analog Hood Position Direct Control");
        telemetry.addLine("  D-Pad U/D: Step Hood Pos +/- 0.01 | BACK: Zero (0.00)");
    }

    // -------------------------------------------------------------------------
    // VISION / APRILTAG TRACKING TEST
    // -------------------------------------------------------------------------

    private void runVisionTrackingTest() {
        if (turret == null) {
            telemetry.addLine("TURRET SUBSYSTEM NOT INITIALIZED");
            return;
        }

        // Drive robot using Gamepad 1 left stick & right stick if drivetrain enabled
        if (isDrivetrainEnabled) {
            drivetrain.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x * 1.1, -gamepad1.right_stick_x);
        }

        if (gamepad1.startWasPressed()) {
            isDrivetrainEnabled = !isDrivetrainEnabled;
        }

        // Select Cluster Target (BLUE_NEAR / BLUE_FAR / RED_NEAR / RED_FAR)
        if (gamepad1.bWasPressed() || gamepad2.bWasPressed()) turret.setSelectedCluster(Turret.AprilTags.BLUE_NEAR);
        if (gamepad1.yWasPressed() || gamepad2.yWasPressed()) turret.setSelectedCluster(Turret.AprilTags.BLUE_FAR);
        if (gamepad1.aWasPressed() || gamepad2.aWasPressed()) turret.setSelectedCluster(Turret.AprilTags.RED_NEAR);
        if (gamepad1.xWasPressed() || gamepad2.xWasPressed()) turret.setSelectedCluster(Turret.AprilTags.RED_FAR);

        // Cycle clusters with Gamepad 2 Right Bumper
        if (gamepad2.rightBumperWasPressed()) {
//            turret.cycleSelectedCluster();
        }

        // Toggle Tracking Source (AprilTagProcessor vs Limelight)
        if (gamepad2.leftBumperWasPressed()) {
            isLimelightTrackingMode = !isLimelightTrackingMode;
            if (isLimelightTrackingMode) {
                turret.startLimelightTracking();
            } else {
                turret.setControlMode(Turret.ControlMode.POSITION);
            }
        }

//        // Live Limelight PD & Deadband Tuning on Gamepad 2
//        if (isLimelightTrackingMode) {
//            if (gamepad2.dpadUpWasPressed()) turret.incrementLimelightKP(0.002);
//            if (gamepad2.dpadDownWasPressed()) turret.incrementLimelightKP(-0.002);
//            if (gamepad2.dpadRightWasPressed()) turret.incrementLimelightKD(0.001);
//            if (gamepad2.dpadLeftWasPressed()) turret.incrementLimelightKD(-0.001);
//        }

        // Execute cluster tracking logic
        if (isLimelightTrackingMode) {
            // Limelight pipeline 0 tracks target tx automatically in update()
        } else if (aprilTagProcessor != null) {
            turret.trackSelectedCluster(aprilTagProcessor);
        }

        // Diagnostics & Telemetry
        telemetry.addLine("--- VISION / APRILTAG TURRET TRACKING ---");
        telemetry.addData("Vision Tracking Source", isLimelightTrackingMode ? "LIMELIGHT 3A" : "APRILTAG PROCESSOR (WEBCAM 1)");
        telemetry.addData("Target Cluster", turret.getSelectedCluster());

        int detectionsCount = (aprilTagProcessor != null && aprilTagProcessor.getDetections() != null)
                ? aprilTagProcessor.getDetections().size() : 0;
        telemetry.addData("AprilTag Detections Count", detectionsCount);
        telemetry.addData("Limelight Target Found", turret.hasTarget() ? "YES" : "NO / SEARCHING");
        telemetry.addData("Drivetrain Active", isDrivetrainEnabled);

        if (!isLimelightTrackingMode && aprilTagProcessor != null) {
            List<AprilTagDetection> detections = aprilTagProcessor.getDetections();
            if (detections != null && detections.size() > 0) {
                telemetry.addLine("\n--- DETECTED APRILTAGS (WEBCAM 1) ---");
                for (AprilTagDetection det : detections) {
                    if (det != null && det.ftcPose != null) {
                        int tagId = (det instanceof AprilTagSingleDetection) ? ((AprilTagSingleDetection) det).id : -1;
                        telemetry.addLine(String.format(Locale.US,
                                "Tag ID #%d | Bearing: %.2f deg | Range: %.1f in | Yaw: %.1f deg",
                                tagId, det.ftcPose.bearing, det.ftcPose.range, det.ftcPose.yaw));
                    }
                }
            }
        }

        turret.addTelemetry(telemetry);

        displayVisionTrackingControlsTelemetry();
    }

    private void displayVisionTrackingControlsTelemetry() {
        telemetry.addLine("\n=== GAMEPAD 1 CONTROLS ===");
        telemetry.addLine("  Left Stick: Drive / Strafe | Right Stick: Turn");
        telemetry.addLine("  B: BLUE_NEAR | Y: BLUE_FAR | A: RED_NEAR | X: RED_FAR");
        telemetry.addLine("  START: Toggle Drivetrain Active");

        telemetry.addLine("\n=== GAMEPAD 2 CONTROLS ===");
        telemetry.addLine("  Right Bumper: Cycle Active Cluster (" + turret.getSelectedCluster() + ")");
        telemetry.addLine("  Left Bumper: Toggle Source (Webcam AprilTag <-> Limelight 3A)");
        telemetry.addLine("  B: BLUE_NEAR | Y: BLUE_FAR | A: RED_NEAR | X: RED_FAR");
        telemetry.addLine("  L3 (Click) or BACK + D-Pad U/D: Cycle Test Routines");
    }
}