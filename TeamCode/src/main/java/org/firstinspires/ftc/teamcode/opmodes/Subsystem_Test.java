package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.MovingStatistics;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.BeamBreak;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.util.FlowerWedge;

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

    private static final double P_INCREMENT = 0.001;
    private static final double I_INCREMENT = 0.0001;
    private static final double D_INCREMENT = 0.0001;
    private static final double F_INCREMENT = 0.001;

    private static final double WEDGE_P_INCREMENT = 0.00001;
    private static final double WEDGE_I_INCREMENT = 0.0001;
    private static final double WEDGE_D_INCREMENT = 0.000001;
    private static final double WEDGE_F_INCREMENT = 0.001;

    // 0 = INTAKE MOTOR, 1 = FEEDER MOTOR, 2 = SHOOTER MOTOR 1, 3 = SHOOTER MOTOR 2, 4 = FLOWER WEDGE LIFT
    private static final String[] MOTOR_NAMES = {
            "INTAKE MOTOR",
            "FEEDER MOTOR",
            "SHOOTER MOTOR 1",
            "SHOOTER MOTOR 2",
            "FLOWER WEDGE LIFT"
    };

    // Subsystem Test Routines (0=A, 1=B, 2=C, 3=D, 4=E, 5=F, 6=G)
    private static final String[] VARIANT_LABELS = {"A", "B", "C", "D", "E", "F", "G"};
    private static final String[] TEST_TITLES = {
            "Drivetrain",
            "Intake",
            "Shooter",
            "Turret",
            "Shooter & Intake",
            "Servos",
            "Sensors"
    };

    // =========================================================================
    // SUBSYSTEMS & HARDWARE
    // =========================================================================

    private RobotHardware robot;
    private Drivetrain drivetrain;
    private Intake intake;
    private Shooter shooter;
    private BeamBreak beamBreak;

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
    private double feederTestSpeed = 0.0;
    private double shooter1TestSpeed = 0.0;
    private double shooter2TestSpeed = 0.0;

    private double shooter1TestRPM = 0.0;
    private double shooter2TestRPM = 0.0;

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
        shooter = new Shooter(robot);
        beamBreak = new BeamBreak(robot);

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
        if (shooter != null) shooter.stop();

        System.out.printf("SUBSYSTEM TEST START: Variant=%s, Title=%s%n",
                VARIANT_LABELS[selectedTestIndex], TEST_TITLES[selectedTestIndex]);

        telemetry.clearAll();
    }

    @Override
    public void loop() {
        for (LynxModule module : robot.allHubs) {
            module.clearBulkCache();
        }

        loopTimer.reset();

        telemetry.addLine(String.format("=== RUNNING TEST %s: %s ===",
                VARIANT_LABELS[selectedTestIndex], TEST_TITLES[selectedTestIndex].toUpperCase(Locale.US)));
        telemetry.addLine("------------------------------------------");

        switch (selectedTestIndex) {
            case 0: // Variant A
                runDrivetrainTest();
                break;
            case 1: // Variant B
                runIntakeTest();
                break;
            case 2: // Variant C
                runShooterTest();
                break;
            case 3: // Variant D
                runTurretTest();
                break;
            case 4: // Variant E
                runMotorTest();
                break;
            case 5: // Variant F
                runServoTest();
                break;
            case 6: // Variant G
                runSensorTest();
                break;
        }

        drivetrain.update();
        intake.update();
        if (shooter != null) shooter.update();

        updateTelemetry();

        loopTimes.add(loopTimer.nanoseconds());
    }

    @Override
    public void stop() {
        intake.closeDebug();
        if (shooter != null) shooter.setDebug(false);
        if (beamBreak != null) beamBreak.close();

        intake.stop();
        drivetrain.stop();
        if (shooter != null) shooter.stop();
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
        telemetry.update();
    }

    private void displayControlsTelemetry() {
        telemetry.addLine("\n=== GAMEPAD 1 (DRIVER CONTROLS) ===");
        telemetry.addLine("  Left Stick: Drive / Strafe | Right Stick: Turn");
        telemetry.addLine("  L/R Bumpers: Cycle Active Selection (" + MOTOR_NAMES[activeMotorIndex] + ")");
        telemetry.addLine("  D-Pad U/D: Adj Speed/RPM/Pos | D-Pad R: Zero (0) | D-Pad L: Reverse");
        telemetry.addLine("  A Button: Toggle Direction Swap (Multiplier: " + (motorDirectionMultiplier > 0 ? "1.0" : "-1.0") + ")");
        telemetry.addLine("  B / X / Y: Deploy Intake Servo Presets (LOW / UP / MID)");
        telemetry.addLine("  START: Toggle Drivetrain Active | BACK: Toggle Subsystem Debug");

        telemetry.addLine("\n=== GAMEPAD 2 (OPERATOR / TUNER CONTROLS) ===");
        telemetry.addLine("  L/R Bumpers: Cycle Active Selection (" + MOTOR_NAMES[activeMotorIndex] + ")");
        telemetry.addLine("  R-Stick Click / START: Toggle Shooter Mode (POWER <-> PID)");

        FlowerWedge wedge = (intake != null) ? intake.getWedgeController() : null;
        if (activeMotorIndex == 4 && wedge != null) {
            telemetry.addLine("  PID TUNING [LIFT]: DPAD U/D: P | DPAD R/L: I | B/A: D | Y/X: F");
        } else if (shooter != null && shooter.getControlMode() == Shooter.ControlMode.PID) {
            telemetry.addLine("  PID TUNING [SHOOTER]: DPAD U/D: P | DPAD R/L: I | B/A: D | Y/X: F");
        }

        telemetry.addLine("  Left Stick Y: Flower Wedge Manual Power");
        telemetry.addLine("  Hold L-Trigger / L-Bumper: Bypass Lift Limit Switch & 0 Boundary");
        telemetry.addLine("  Right Stick Y: Move Intake Servo Position Ticks");
        telemetry.addLine("  Y / A Buttons: Step Intake Servo Position (+/- 0.05)");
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

        // Toggle Shooter Control Mode (Gamepad 2 Right-Stick Click or Gamepad 2 Start)
        if (gamepad2.right_stick_button || gamepad2.startWasPressed()) {
            if (shooter != null) {
                shooter.toggleControlMode();
            }
        }

        // Toggle direction multiplier using Gamepad 1 A button (when not tuning PID)
        if (gamepad1.aWasPressed() && (shooter == null || shooter.getControlMode() != Shooter.ControlMode.PID)) {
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
            setActiveMotorSpeed(0.0);
        }
        if (gamepad1.dpadLeftWasPressed()) {
            setActiveMotorSpeed(-1.0 * motorDirectionMultiplier);
        }

        // Live PID tuning on Controller 2
        handlePidTuning();

        // Safety Range Clipping
        intakeTestSpeed = Range.clip(intakeTestSpeed, -1.0, 1.0);
        feederTestSpeed = Range.clip(feederTestSpeed, -1.0, 1.0);
        shooter1TestSpeed = Range.clip(shooter1TestSpeed, -1.0, 1.0);
        shooter2TestSpeed = Range.clip(shooter2TestSpeed, -1.0, 1.0);

        // Apply control commands to all motors
        intake.setIntakePower(intakeTestSpeed);
        intake.setFeederPower(feederTestSpeed);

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
        } else if (shooter != null && shooter.getControlMode() == Shooter.ControlMode.PID) {
            if (gamepad2.dpadUpWasPressed()) shooter.incrementP(P_INCREMENT, activeMotorIndex);
            if (gamepad2.dpadDownWasPressed()) shooter.incrementP(-P_INCREMENT, activeMotorIndex);
            if (gamepad2.dpadRightWasPressed()) shooter.incrementI(I_INCREMENT, activeMotorIndex);
            if (gamepad2.dpadLeftWasPressed()) shooter.incrementI(-I_INCREMENT, activeMotorIndex);

            if (gamepad2.bWasPressed()) shooter.incrementD(D_INCREMENT, activeMotorIndex);
            if (gamepad2.aWasPressed()) shooter.incrementD(-D_INCREMENT, activeMotorIndex);
            if (gamepad2.yWasPressed()) shooter.incrementF(F_INCREMENT, activeMotorIndex);
            if (gamepad2.xWasPressed()) shooter.incrementF(-F_INCREMENT, activeMotorIndex);
        }
    }

    private void adjustActiveMotorSpeed(double delta) {
        FlowerWedge wedge = (intake != null) ? intake.getWedgeController() : null;
        if (activeMotorIndex == 4 && wedge != null) {
            int posDelta = (delta > 0) ? 50 : -50;
            wedge.setTargetPosition(wedge.getTargetPosition() + posDelta);
        } else if (shooter != null && shooter.getControlMode() == Shooter.ControlMode.PID && (activeMotorIndex == 2 || activeMotorIndex == 3)) {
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

    private void runDrivetrainTest() {
        double leftPower = -gamepad1.left_stick_y;
        double rightPower = -gamepad1.right_stick_y;

        drivetrain.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x * 1.1, -gamepad1.right_stick_x);

        telemetry.addLine("Controls: Left Y -> Left Side | Right Y -> Right Side");
        telemetry.addData("Left Power", String.format(Locale.US, "%.2f", leftPower));
        telemetry.addData("Right Power", String.format(Locale.US, "%.2f", rightPower));
    }

    private void runIntakeTest() {
        if (isDrivetrainEnabled) {
            drivetrain.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x * 1.1, -gamepad1.right_stick_x);
        }
        if (gamepad1.startWasPressed()) {
            isDrivetrainEnabled = !isDrivetrainEnabled;
        }

        // Toggle Subsystem Debug Mode (Gamepad 1 Back or Gamepad 2 Back)
        if (gamepad1.backWasPressed() || gamepad2.backWasPressed()) {
            isIntakeDebugEnabled = !isIntakeDebugEnabled;
            intake.setDebug(isIntakeDebugEnabled);
            if (beamBreak != null) beamBreak.setDebug(isIntakeDebugEnabled);
            if (shooter != null) shooter.setDebug(isIntakeDebugEnabled);
        }

        if (beamBreak != null) {
            beamBreak.update();
        }

        // Process 4-Motor Power & PID Controls
        handle4MotorPowerControl();

        // Intake Deployment Servo Presets
        if (gamepad1.b) intake.setIntakePosition(Intake.IntakePosition.LOW);
        if (gamepad1.x) intake.setIntakePosition(Intake.IntakePosition.UP);
        if (gamepad1.y) intake.setIntakePosition(Intake.IntakePosition.MID);

        if (gamepad2.yWasPressed()) intake.incrementIntakePosition(0.05);
        if (gamepad2.aWasPressed()) intake.incrementIntakePosition(-0.05);

        // Flower Wedge Lift Joystick Control & Position Adjustments (Gamepad 2)
        FlowerWedge wedge = intake.getWedgeController();
        if (wedge != null) {
            // Bypass limit switch and 0-tick boundary when holding Gamepad 2 Left Trigger or Left Bumper
            boolean bypassLimits = (gamepad2.left_trigger > 0.3) || gamepad2.left_bumper;
            wedge.setLimitBypass(bypassLimits);

            double wedgeJoystick = -gamepad2.left_stick_y;
            wedge.setPower(wedgeJoystick);

            if (gamepad2.rightBumperWasPressed()) {
                wedge.setTargetPosition(16500);
            }
            if (gamepad2.rightTriggerWasPressed()) {
                wedge.setTargetPosition(0);
            }
        }

        // Gamepad 2 Right Stick Y: Move Intake Deployment Servo Position Ticks
        double servoStick = -gamepad2.right_stick_y;
        if (Math.abs(servoStick) > 0.05) {
            intake.setIntakePositionTicks(servoStick);
        }

        // Telemetry Reporting
        telemetry.addLine(String.format(">>> ACTIVE SELECTION: [ %s ] <<<", MOTOR_NAMES[activeMotorIndex]));
        telemetry.addData("Debug Mode (BACK)", isIntakeDebugEnabled ? "ENABLED" : "DISABLED (Press BACK)");

        if (isIntakeDebugEnabled) {
            intake.addDebugTelemetry(telemetry);

            if (shooter != null) {
                shooter.addDebugTelemetry(telemetry);
            }

            if (beamBreak != null) {
                telemetry.addLine("\n--- BEAM BREAK SENSORS ---");
                telemetry.addData("Ball Present", beamBreak.isBallPresent() ? "YES" : "NO");
                telemetry.addData("Ball Type", beamBreak.getBallType());
                telemetry.addData("Sensors", "R1:%s R2:%s M3:%s L5:%s L6:%s",
                        beamBreak.isSensorOneClosed() ? "CLOSED" : "OPEN",
                        beamBreak.isSensorTwoClosed() ? "CLOSED" : "OPEN",
                        beamBreak.isSensorThreeClosed() ? "CLOSED" : "OPEN",
                        beamBreak.isSensorFiveClosed() ? "CLOSED" : "OPEN",
                        beamBreak.isSensorSixClosed() ? "CLOSED" : "OPEN");
            }

            boolean plotActive = intake.isDebugEnabled() || (shooter != null && shooter.isDebugEnabled());
            telemetry.addData("UDP Debug Plotter", plotActive ? "ACTIVE (192.168.43.100:7778)" : "OFF");
        } else {
            telemetry.addLine("\n--- 4-MOTOR INDEPENDENT CONTROLS ---");
            telemetry.addData("Active Motor Selected", MOTOR_NAMES[activeMotorIndex]);
            telemetry.addData("Direction Multiplier", motorDirectionMultiplier > 0 ? "NORMAL (1.0)" : "REVERSED (-1.0)");
            telemetry.addData("Intake Motor Power", "%.2f (RPM: %.0f)", intakeTestSpeed, intake.getIntakeRPM());
            telemetry.addData("Feeder Motor Power", "%.2f (RPM: %.0f)", feederTestSpeed, intake.getFeederRPM());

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
            telemetry.addData("Drivetrain Active", isDrivetrainEnabled);

            telemetry.addLine("\n--- FLOWER WEDGE LIFT ---");
            if (wedge != null) {
                telemetry.addData("Lift Mode", wedge.getLocalizationMode());
                telemetry.addData("Lift Current Pos", wedge.getLiftPosition());
                telemetry.addData("Lift Target Pos", wedge.getTargetPosition());
                telemetry.addData("Lift Bottom Limit", wedge.isBottomLimitPressed());
                telemetry.addData("Lift Top Limit", wedge.isTopLimitPressed());
            }
        }

        displayControlsTelemetry();
    }

    private void runServoTest() {
        telemetry.addLine("Running Servo Diagnostics...");
    }

    private void runMotorTest() {
        runIntakeTest();
    }

    private void runTurretTest() {
        telemetry.addLine("Running Turret Diagnostics...");
    }

    private void runShooterTest() {
        if (isDrivetrainEnabled) {
            drivetrain.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x * 1.1, -gamepad1.right_stick_x);
        }

        if (gamepad1.startWasPressed()) {
            isDrivetrainEnabled = !isDrivetrainEnabled;
        }

        handle4MotorPowerControl();

        telemetry.addLine(String.format(">>> ACTIVE SELECTION: [ %s ] <<<", MOTOR_NAMES[activeMotorIndex]));
        telemetry.addLine("\n--- 4-MOTOR INDEPENDENT POWER & PID CONTROLS ---");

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

    private void runSensorTest() {
        telemetry.addLine("Reading live hardware sensors...");
    }
}
