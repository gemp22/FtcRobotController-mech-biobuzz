package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.MovingStatistics;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.util.FlowerWedge;

import java.util.Locale;

/**
 * Subsystem Diagnostic & Testing Manager.
 *
 * Select a subsystem test variant using D-Pad UP/DOWN during init_loop().
 * Press START on the Driver Station to run the active test mode.
 */
@Utility(name = "Subsystem Test")
public class Subsystem_Test extends OpMode {

    // --- Subsystems & Hardware ---
    private RobotHardware robot;
    private Drivetrain drivetrain;
    private Intake intake;
    private Shooter shooter;

    private ElapsedTime loopTimer = new ElapsedTime();
    private MovingStatistics loopTimes = new MovingStatistics(100);

    private static final double INTAKE_POSITION_INCREMENT = 0.05;
    private static final double INTAKE_SPEED_INCREMENT = 0.05;
    private static final double SHOOTER_RPM_INCREMENT = 100.0;

    // --- Intake & Flower Wedge Test State ---
    private double intakeTestSpeed = 0.0;
    private double feederTestSpeed = 0.0;
    private boolean intakeMode = true;

    // --- Selection State ---
    private int selectedTestIndex = 0; // 0=A, 1=B, 2=C, 3=D, 4=E, 5=F, 6=G
    private final String[] variantLabels = {"A", "B", "C", "D", "E", "F", "G"};
    private static final String[] TEST_TITLES = {
            "Drivetrain",
            "Intake",
            "Shooter",
            "Turret",
            "Motors",
            "Servos",
            "Sensors"
    };
    private boolean isDrivetrainEnabled = true;
    private boolean isShooterPIDMode = false;

    @Override
    public void init() {
        telemetry.addData("Status", "Initializing Subsystem Tester...");

        robot = new RobotHardware();
        robot.init(hardwareMap);

        drivetrain = new Drivetrain(robot);
        intake = new Intake(robot);
        // shooter = new Shooter(robot);
        // turret = new Turret(robot);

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

        // Handle Subsystem Selection (Vertical DPAD)
        if (gamepad1.dpadDownWasPressed()) {
            selectedTestIndex = (selectedTestIndex + 1) % variantLabels.length;
        }
        if (gamepad1.dpadUpWasPressed()) {
            selectedTestIndex = (selectedTestIndex + variantLabels.length - 1) % variantLabels.length;
        }

        displayMenuUI();
    }

    @Override
    public void start() {
        intake.stop();

        System.out.printf("SUBSYSTEM TEST START: Variant=%s, Title=%s%n",
                variantLabels[selectedTestIndex], TEST_TITLES[selectedTestIndex]);

        telemetry.clearAll();
    }

    @Override
    public void loop() {
        for (LynxModule module : robot.allHubs) {
            module.clearBulkCache();
        }

        loopTimer.reset();

        telemetry.addLine(String.format("=== RUNNING TEST %s: %s ===",
                variantLabels[selectedTestIndex], TEST_TITLES[selectedTestIndex].toUpperCase(Locale.US)));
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
        intake.stop();
        drivetrain.stop();
        if (shooter != null) shooter.stop();
    }

    private void displayMenuUI() {
        telemetry.addLine("=== SUBSYSTEM TEST SELECTION ===");
        telemetry.addData("Selected Variant", variantLabels[selectedTestIndex]);
        telemetry.addData("Selected Test", TEST_TITLES[selectedTestIndex]);

        telemetry.addLine("\n=== SUBSYSTEM SELECTION (D-Pad) ===");

        for (int i = 0; i < variantLabels.length; i++) {
            printVariantLine(variantLabels[i], TEST_TITLES[i], i);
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

        // Intake & Feeder Dual-Motor Power Tuning
        if (gamepad1.leftBumperWasPressed() || gamepad1.rightBumperWasPressed() ||
            gamepad2.leftBumperWasPressed() || gamepad2.rightBumperWasPressed()) {
            intakeMode = !intakeMode;
        }

        if (intakeMode) {
            if (gamepad1.dpadUpWasPressed()) intakeTestSpeed += INTAKE_SPEED_INCREMENT;
            if (gamepad1.dpadDownWasPressed()) intakeTestSpeed -= INTAKE_SPEED_INCREMENT;
            if (gamepad1.dpadRightWasPressed()) intakeTestSpeed = 0;
            if (gamepad1.dpadLeftWasPressed()) intakeTestSpeed = -1;
        } else {
            if (gamepad1.dpadUpWasPressed()) feederTestSpeed += INTAKE_SPEED_INCREMENT;
            if (gamepad1.dpadDownWasPressed()) feederTestSpeed -= INTAKE_SPEED_INCREMENT;
            if (gamepad1.dpadRightWasPressed()) feederTestSpeed = 0;
            if (gamepad1.dpadLeftWasPressed()) feederTestSpeed = -1;
        }

        intakeTestSpeed = Range.clip(intakeTestSpeed, -1.0, 1.0);
        feederTestSpeed = Range.clip(feederTestSpeed, -1.0, 1.0);

        intake.setIntakePower(intakeTestSpeed);
        intake.setFeederPower(feederTestSpeed);

        // Intake Deployment Servo Presets
        if (gamepad1.b) intake.setIntakePosition(Intake.IntakePosition.LOW);
        if (gamepad1.x) intake.setIntakePosition(Intake.IntakePosition.UP);
        if (gamepad1.y) intake.setIntakePosition(Intake.IntakePosition.MID);

        if (gamepad2.yWasPressed()) intake.incrementIntakePosition(0.05);
        if (gamepad2.aWasPressed()) intake.incrementIntakePosition(-0.05);

        // Flower Wedge Lift Joystick Distance Control & Preset Targets (G2)
        FlowerWedge wedge = intake.getWedgeController();
        if (wedge != null) {
            double wedgeJoystick = -gamepad2.left_stick_y;
            if (Math.abs(wedgeJoystick) > 0.05) {
                wedge.setPower(wedgeJoystick);
            } else if (wedge.isManualMode()) {
                wedge.setPower(0);
            }

            if (gamepad2.a) wedge.setTargetPosition(Intake.POSITION_BOTTOM);
            if (gamepad2.b) wedge.setTargetPosition(Intake.POSITION_MIDDLE);
            if (gamepad2.y) wedge.setTargetPosition(Intake.POSITION_TOP);

            if (gamepad2.dpadUpWasPressed()) {
                wedge.setTargetPosition(wedge.getTargetPosition() + 50);
            }
            if (gamepad2.dpadDownWasPressed()) {
                wedge.setTargetPosition(wedge.getTargetPosition() - 50);
            }
        }

        // G2 Right Stick Y: Intake Deployment Servo Position Joystick Control
        double servoStick = -gamepad2.right_stick_y;
        if (Math.abs(servoStick) > 0.05) {
            intake.setIntakePositionTicks(servoStick);
        }

        // Telemetry Reporting
        telemetry.addLine("\n--- INTAKE & FEEDER DUAL-MOTOR CONTROLS ---");
        telemetry.addData("Tuning Mode", intakeMode ? "INTAKE MOTOR" : "FEEDER MOTOR");
        telemetry.addData("Intake Motor Power", "%.2f (RPM: %.0f)", intakeTestSpeed, intake.getIntakeRPM());
        telemetry.addData("Feeder Motor Power", "%.2f (RPM: %.0f)", feederTestSpeed, intake.getFeederRPM());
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

        telemetry.addLine("\n--- CONTROLS ---");
        telemetry.addLine("G1: L-Bumper: Toggle Intake/Feeder Mode | DPAD U/D: Adjust Speed");
        telemetry.addLine("G1: B: LOW | X: UP | Y: MID (Deploy) | START: Toggle Drive");
        telemetry.addLine("G2: Left Stick Y: Flower Wedge Manual Power / Joystick Distance");
        telemetry.addLine("G2: Right Stick Y: Move Intake Servo Position");
        telemetry.addLine("G2: A: BOTTOM | B: MID | Y: TOP (Position Presets)");
        telemetry.addLine("G2: DPAD U/D: Adjust Target Position (+/- 50 Ticks)");
    }

    private void runServoTest() {
    }

    private void runMotorTest() {
    }

    private void runTurretTest() {
    }

    private void runShooterTest() {
        if (isDrivetrainEnabled) {
            drivetrain.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x * 1.1, -gamepad1.right_stick_x);
        }

        if (gamepad1.startWasPressed()) {
            isDrivetrainEnabled = !isDrivetrainEnabled;
        }

        if (isShooterPIDMode && shooter != null) {
            if (gamepad1.rightBumperWasPressed()) {
                shooter.flyWheel1.incrementRPM(SHOOTER_RPM_INCREMENT);
            }
            if (gamepad1.leftBumperWasPressed()) {
                shooter.flyWheel1.incrementRPM(-SHOOTER_RPM_INCREMENT);
            }
            if (gamepad2.rightBumperWasPressed()) {
                shooter.flyWheel2.incrementRPM(SHOOTER_RPM_INCREMENT);
            }
            if (gamepad2.leftBumperWasPressed()) {
                shooter.flyWheel2.incrementRPM(-SHOOTER_RPM_INCREMENT);
            }
        }
    }

    private void runSensorTest() {
        telemetry.addLine("Reading live hardware sensors...");
    }
}
