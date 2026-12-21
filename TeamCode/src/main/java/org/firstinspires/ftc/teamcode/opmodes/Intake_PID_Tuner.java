package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.MovingStatistics;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.FlowerWedge;

/**
 * A TeleOp for live power testing of the 4 independent motors
 * (Intake, Feeder, Shooter 1, Shooter 2) and Flower Wedge Lift assembly.
 *
 * --- CONTROLS (Gamepad 1 - Driver) ---
 * Left / Right Bumper: Cycle active motor (Intake, Feeder, Shooter 1, Shooter 2)
 * D-Pad Up/Down: Increase / Decrease active motor power (+/- 0.05)
 * D-Pad Right: Reset active motor power to 0
 * D-Pad Left: Full Reverse (-1.0)
 * B / X / Y: Deploy Intake Servo (LOW / UP / MID)
 *
 * --- CONTROLS (Gamepad 2 - Flower Wedge Lift Controller) ---
 * Left Stick Y: Flower Wedge Manual Power / Distance Actuation
 * Button A / B / Y: Target Position Presets (BOTTOM / MIDDLE / TOP)
 * D-Pad Up / Down: Adjust Target Position (+/- 50 Ticks)
 */
@Disabled
@Utility(name = "Intake & Shooter Power Tuner")
public class Intake_PID_Tuner extends OpMode {

    private RobotHardware robot;
    private Intake intake;
    private Shooter shooter;
    private Drivetrain drivetrain;
    private Turret turret;

    private MovingStatistics loopTimes = new MovingStatistics(100);
    private ElapsedTime loopTimer = new ElapsedTime();

    private double intakeSpeed = 0.0;
    private double feederSpeed = 0.0;
    private double shooter1Speed = 0.0;
    private double shooter2Speed = 0.0;

    // 0=INTAKE, 1=FEEDER, 2=SHOOTER 1, 3=SHOOTER 2
    private int activeMotorIndex = 0;
    private static final String[] MOTOR_NAMES = {
            "INTAKE MOTOR",
            "FEEDER MOTOR",
            "SHOOTER MOTOR 1",
            "SHOOTER MOTOR 2"
    };

    @Override
    public void init() {
        robot = new RobotHardware();
        robot.init(hardwareMap);
        intake = new Intake(robot);
        shooter = new Shooter(robot);
        drivetrain = new Drivetrain(robot);
        turret = new Turret(robot);

        telemetry.addLine("Intake & Shooter 4-Motor Power Tuner Initialized.");
        telemetry.addLine("G1: Drive & 4-Motor Tuning | G2: Flower Wedge Distance Control");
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

        // G1/G2: Active Motor Selection (Bumpers)
        if (gamepad1.rightBumperWasPressed() || gamepad2.rightBumperWasPressed()) {
            activeMotorIndex = (activeMotorIndex + 1) % 4;
        }
        if (gamepad1.leftBumperWasPressed() || gamepad2.leftBumperWasPressed()) {
            activeMotorIndex = (activeMotorIndex + 3) % 4;
        }

        if (gamepad1.b) intake.setIntakePosition(Intake.IntakePosition.LOW);
        if (gamepad1.x) intake.setIntakePosition(Intake.IntakePosition.UP);
        if (gamepad1.y) intake.setIntakePosition(Intake.IntakePosition.MID);

        // Adjust selected motor speed
        if (gamepad1.dpadUpWasPressed()) adjustActiveMotorSpeed(0.05);
        if (gamepad1.dpadDownWasPressed()) adjustActiveMotorSpeed(-0.05);
        if (gamepad1.dpadRightWasPressed()) setActiveMotorSpeed(0.0);
        if (gamepad1.dpadLeftWasPressed()) setActiveMotorSpeed(-1.0);

        intakeSpeed = Range.clip(intakeSpeed, -1.0, 1.0);
        feederSpeed = Range.clip(feederSpeed, -1.0, 1.0);
        shooter1Speed = Range.clip(shooter1Speed, -1.0, 1.0);
        shooter2Speed = Range.clip(shooter2Speed, -1.0, 1.0);

        intake.setIntakePower(intakeSpeed);
        intake.setFeederPower(feederSpeed);
        if (shooter != null) {
            shooter.setShooter1Power(shooter1Speed);
            shooter.setShooter2Power(shooter2Speed);
        }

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
        if (shooter != null) shooter.update(intake, turret, drivetrain);

        // Telemetry Update
        updateTelemetry();

        loopTimes.add(loopTimer.nanoseconds());
    }

    private void adjustActiveMotorSpeed(double delta) {
        switch (activeMotorIndex) {
            case 0: intakeSpeed += delta; break;
            case 1: feederSpeed += delta; break;
            case 2: shooter1Speed += delta; break;
            case 3: shooter2Speed += delta; break;
        }
    }

    private void setActiveMotorSpeed(double speed) {
        switch (activeMotorIndex) {
            case 0: intakeSpeed = speed; break;
            case 1: feederSpeed = speed; break;
            case 2: shooter1Speed = speed; break;
            case 3: shooter2Speed = speed; break;
        }
    }

    private void updateTelemetry() {
        FlowerWedge wedge = intake.getWedgeController();

        telemetry.addData("Loop (Hz)", "%.1f", 1 / (loopTimes.getMean() / 1e9));
        telemetry.addData("Active Motor Selected", MOTOR_NAMES[activeMotorIndex]);

        telemetry.addData("Intake Motor Power", "%.2f (RPM: %.0f)", intakeSpeed, intake.getIntakeRPM());
        telemetry.addData("Feeder Motor Power", "%.2f (RPM: %.0f)", feederSpeed, intake.getFeederRPM());
        if (shooter != null) {
            telemetry.addData("Shooter 1 Power", "%.2f (RPM: %.0f)", shooter1Speed, shooter.getShooter1RPM());
            telemetry.addData("Shooter 2 Power", "%.2f (RPM: %.0f)", shooter2Speed, shooter.getShooter2RPM());
        }
        telemetry.addData("Intake Deploy State", intake.getIntakePosition());

        telemetry.addLine("\n--- FLOWER WEDGE LIFT ---");
        if (wedge != null) {
//            telemetry.addData("Lift Mode", wedge.getLocalizationMode());
            telemetry.addData("Lift Current Pos", wedge.getLiftPosition());
            telemetry.addData("Lift Target Pos", wedge.getTargetPosition());
            telemetry.addData("Lift Bottom Limit", wedge.isBottomLimitPressed());
            telemetry.addData("Lift Top Limit", wedge.isTopLimitPressed());
        }

        telemetry.addLine("\n--- CONTROLS ---");
        telemetry.addLine("G1/G2: L/R Bumper: Cycle Active Motor | D-Pad U/D: Adj Power (+/- 0.05)");
        telemetry.addLine("G1: D-Pad Right: Zero (0) | D-Pad Left: Reverse (-1)");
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
        if (shooter != null) shooter.stop();
    }
}
