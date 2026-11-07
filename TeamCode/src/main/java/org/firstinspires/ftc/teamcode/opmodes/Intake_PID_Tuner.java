package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.MovingStatistics;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.util.FlowerWedge;

/**
 * A TeleOp for live power and distance testing of the dual-motor Intake subsystem
 * (Intake & Feeder motors) and Flower Wedge Lift assembly.
 *
 * --- CONTROLS (Gamepad 1 - Driver) ---
 * Left Bumper: Toggle Intake vs Feeder Motor tuning mode
 * D-Pad Up/Down: Increase / Decrease active motor power (+/- 0.05)
 * D-Pad Right: Reset active motor power to 0
 * B / X / Y: Deploy Intake Servo (LOW / UP / MID)
 *
 * --- CONTROLS (Gamepad 2 - Flower Wedge Lift Controller) ---
 * Left Stick Y: Flower Wedge Manual Power / Distance Actuation
 * Button A / B / Y: Target Position Presets (BOTTOM / MIDDLE / TOP)
 * D-Pad Up / Down: Adjust Target Position (+/- 50 Ticks)
 */
@Utility(name = "Intake Power Tuner")
public class Intake_PID_Tuner extends OpMode {

    private RobotHardware robot;
    private Intake intake;
    private Drivetrain drivetrain;

    private MovingStatistics loopTimes = new MovingStatistics(100);
    private ElapsedTime loopTimer = new ElapsedTime();

    private double intakeSpeed = 0.0;
    private double feederSpeed = 0.0;

    private boolean intakeMode = true;

    @Override
    public void init() {
        robot = new RobotHardware();
        robot.init(hardwareMap);
        intake = new Intake(robot);
        drivetrain = new Drivetrain(robot);

        telemetry.addLine("Intake Power & Flower Wedge Tuner Initialized.");
        telemetry.addLine("G1: Drive & Dual-Motor Intake | G2: Flower Wedge Distance Control");
        telemetry.update();
    }

    @Override
    public void loop() {
        loopTimer.reset();

        for (LynxModule module : robot.allHubs) {
            module.clearBulkCache();
        }

        // G1: Driving
        drivetrain.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x * 1.1, -gamepad1.right_stick_x);

        // G1: Intake & Feeder Motor Tuning
        if (gamepad1.leftBumperWasPressed()) intakeMode = !intakeMode;

        if (gamepad1.b) intake.setIntakePosition(Intake.IntakePosition.LOW);
        if (gamepad1.x) intake.setIntakePosition(Intake.IntakePosition.UP);
        if (gamepad1.y) intake.setIntakePosition(Intake.IntakePosition.MID);

        if (intakeMode) {
            if (gamepad1.dpadUpWasPressed()) intakeSpeed += .05;
            if (gamepad1.dpadDownWasPressed()) intakeSpeed -= .05;
            if (gamepad1.dpadRightWasPressed()) intakeSpeed = 0;
        } else {
            if (gamepad1.dpadUpWasPressed()) feederSpeed += .05;
            if (gamepad1.dpadDownWasPressed()) feederSpeed -= .05;
            if (gamepad1.dpadRightWasPressed()) feederSpeed = 0;
        }

        intakeSpeed = Math.max(Math.min(intakeSpeed, 1.0), -1.0);
        feederSpeed = Math.max(Math.min(feederSpeed, 1.0), -1.0);

        intake.setIntakePower(intakeSpeed);
        intake.setFeederPower(feederSpeed);

        // G2: Flower Wedge Lift Joystick Distance Control & Preset Targets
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

        // Subsystem Heartbeats
        drivetrain.update();
        intake.update();

        // Telemetry Update
        updateTelemetry();

        loopTimes.add(loopTimer.nanoseconds());
    }

    private void updateTelemetry() {
        FlowerWedge wedge = intake.getWedgeController();

        telemetry.addData("Loop (Hz)", "%.1f", 1 / (loopTimes.getMean() / 1e9));
        telemetry.addData("Tuner Mode", intakeMode ? "INTAKE MOTOR" : "FEEDER MOTOR");

        telemetry.addData("Intake RPM", "Act:%.0f", intake.getIntakeRPM());
        telemetry.addData("Feeder RPM", "Act:%.0f", intake.getFeederRPM());
        telemetry.addData("Intake Deploy State", intake.getIntakePosition());
        telemetry.addData("Intake Motor Power", intakeSpeed);
        telemetry.addData("Feeder Motor Power", feederSpeed);

        telemetry.addLine("\n--- FLOWER WEDGE LIFT ---");
        if (wedge != null) {
            telemetry.addData("Lift Mode", wedge.getLocalizationMode());
            telemetry.addData("Lift Current Pos", wedge.getLiftPosition());
            telemetry.addData("Lift Target Pos", wedge.getTargetPosition());
            telemetry.addData("Lift Bottom Limit", wedge.isBottomLimitPressed());
            telemetry.addData("Lift Top Limit", wedge.isTopLimitPressed());
        }

        telemetry.addLine("\n--- CONTROLS ---");
        telemetry.addLine("G1: Left Bumper: Toggle Intake/Feeder Mode | D-Pad U/D: Adj Power");
        telemetry.addLine("G1: B: LOW | X: UP | Y: MID (Deployment)");
        telemetry.addLine("G2: Left Stick Y: Flower Wedge Manual Power / Joystick Distance");
        telemetry.addLine("G2: A: BOTTOM | B: MID | Y: TOP (Position Targets)");
        telemetry.addLine("G2: D-Pad U/D: Adjust Target Position (+/- 50 Ticks)");

        telemetry.update();
    }

    @Override
    public void stop() {
        drivetrain.stop();
        intake.stop();
    }
}
