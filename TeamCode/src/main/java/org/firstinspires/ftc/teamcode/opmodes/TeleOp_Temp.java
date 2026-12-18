package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

import java.util.Locale;

/**
 * Simple OpMode to tune and find a new Intake Servo Position.
 * Starts at UP / HIGH position (0.10) and allows incrementing via Gamepad D-Pad and Buttons.
 */
@Utility(name = "TeleOp Intake Position Finder")
public class TeleOp_Temp extends OpMode {

    private RobotHardware robot;
    private Intake intake;

    // Default Starting Position for UP / HIGH
    private static final double START_UP_POSITION = 0.10;
    private double currentPosition = START_UP_POSITION;

    private static final double COARSE_STEP = 0.05;
    private static final double FINE_STEP = 0.01;
    private static final double VERY_FINE_STEP = 0.002;

    @Override
    public void init() {
        robot = new RobotHardware();
        robot.init(hardwareMap);

        intake = new Intake(robot);
        currentPosition = START_UP_POSITION;

        if (intake != null) {
            intake.setIntakePosition(Intake.IntakePosition.UP);
            intake.setIntakePositionTicks(currentPosition);
        }

        telemetry.addLine("=== INTAKE POSITION FINDER INITIALIZED ===");
        telemetry.addData("Starting Position (HIGH / UP)", "%.3f", currentPosition);
        telemetry.update();
    }

    @Override
    public void start() {
        currentPosition = START_UP_POSITION;
        if (intake != null) {
            intake.setIntakePositionTicks(currentPosition);
        }
    }

    @Override
    public void loop() {
        // --- COARSE / FINE INCREMENTS (Gamepad 1 D-Pad) ---
        if (gamepad1.dpadUpWasPressed()) {
            currentPosition += COARSE_STEP;
        }
        if (gamepad1.dpadDownWasPressed()) {
            currentPosition -= COARSE_STEP;
        }
        if (gamepad1.dpadRightWasPressed()) {
            currentPosition += FINE_STEP;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            currentPosition -= FINE_STEP;
        }

        // --- BUMPER VERY FINE INCREMENTS (+/- 0.002) ---
        if (gamepad1.rightBumperWasPressed()) {
            currentPosition += VERY_FINE_STEP;
        }
        if (gamepad1.leftBumperWasPressed()) {
            currentPosition -= VERY_FINE_STEP;
        }

        // --- PRESETS ---
        if (gamepad1.yWasPressed()) {
            currentPosition = 0.10; // HIGH / UP
        }
        if (gamepad1.xWasPressed()) {
            currentPosition = 0.25; // MID
        }
        if (gamepad1.bWasPressed()) {
            currentPosition = 0.40; // LOW
        }

        // --- CONTINUOUS RIGHT STICK ADJUSTMENT ---
        double stick = -gamepad1.right_stick_y;
        if (Math.abs(stick) > 0.05) {
            currentPosition += stick * 0.001;
        }

        // Range Clip Safety (0.0 to 1.0)
        currentPosition = Range.clip(currentPosition, 0.0, 1.0);

        // Apply Position to Servo
        if (intake != null) {
            intake.setIntakePositionTicks(currentPosition);
            intake.update();
        }

        // --- TELEMETRY ---
        telemetry.addLine("=== INTAKE SERVO POSITION FINDER ===");
        telemetry.addData(">> CURRENT SERVO POSITION <<", String.format(Locale.US, "%.4f", currentPosition));

        telemetry.addLine("\n--- CONTROLS ---");
        telemetry.addLine("  D-Pad UP / DOWN : Coarse Step (+/- 0.05)");
        telemetry.addLine("  D-Pad RIGHT / LEFT : Fine Step (+/- 0.01)");
        telemetry.addLine("  R / L Bumpers : Very Fine Step (+/- 0.002)");
        telemetry.addLine("  Y Button : Preset HIGH (0.10)");
        telemetry.addLine("  X Button : Preset MID (0.25)");
        telemetry.addLine("  B Button : Preset LOW (0.40)");
        telemetry.addLine("  Right Stick Y : Continuous Analog Adjustment");

        telemetry.update();
    }

    @Override
    public void stop() {
        if (intake != null) {
            intake.stop();
        }
    }
}
