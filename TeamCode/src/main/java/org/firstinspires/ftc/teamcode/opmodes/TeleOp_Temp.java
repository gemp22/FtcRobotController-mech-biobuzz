package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.MovingStatistics;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

/**
 * Feeder Subsystem PID Speed Tuner & Staging Control OpMode.
 * Allows live PID velocity speed (RPM) adjustments for all three feeder states:
 * 1. Feeding RPM (Normal feeding)
 * 2. Shooting RPM (Trigger pulled / shooting override)
 * 3. Staging RPM (Slow feeding when bottom beam is blocked)
 */
@Utility(name = "TeleOp Feeder PID Speed Tuner")
public class TeleOp_Temp extends OpMode {

    private RobotHardware robot;
    private Intake intake;

    private static final double RPM_INCREMENT = 100.0;

    // Active speed state selection: 0 = FEEDING RPM, 1 = SHOOTING RPM, 2 = STAGING RPM
    private int activeSpeedIndex = 0;
    private static final String[] SPEED_STATE_NAMES = {
            "FEEDING RPM",
            "SHOOTING RPM",
            "STAGING RPM"
    };

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final MovingStatistics loopTimes = new MovingStatistics(100);

    @Override
    public void init() {
        telemetry.addData("Status", "Initializing Feeder PID Speed Tuner...");

        robot = new RobotHardware();
        robot.init(hardwareMap);

        intake = new Intake(robot);
        // Ensure feeder is in PID control mode for speed tuning
        intake.setFeederControlMode(Intake.ControlMode.PID);

        telemetry.addData("Status", "Ready. Press START to tune Feeder PID Speeds.");
        telemetry.update();
    }

    @Override
    public void start() {
        intake.stop();
        telemetry.clearAll();
        intake.setIntakeState(Intake.IntakePosition.LOW);
    }

    @Override
    public void loop() {
        loopTimer.reset();

        for (LynxModule module : robot.allHubs) {
            module.clearBulkCache();
        }

        // --- CONTROLS ---

        // Shooting Override (Right Trigger > 0.3)
        boolean isShootingOverride = (gamepad1.right_trigger > 0.3 || gamepad2.right_trigger > 0.3);
        intake.shoot(isShootingOverride);

        // Cycle Active Speed State (Bumpers)
        if (gamepad1.rightBumperWasPressed() || gamepad2.rightBumperWasPressed()) {
            activeSpeedIndex = (activeSpeedIndex + 1) % 3;
        }
        if (gamepad1.leftBumperWasPressed() || gamepad2.leftBumperWasPressed()) {
            activeSpeedIndex = (activeSpeedIndex + 2) % 3; // +2 mod 3 is equivalent to -1 mod 3
        }

        // Adjust Selected Speed State (D-Pad Up / Down)
        if (gamepad1.dpadUpWasPressed() || gamepad2.dpadUpWasPressed()) {
            adjustActiveSpeed(RPM_INCREMENT);
        }
        if (gamepad1.dpadDownWasPressed() || gamepad2.dpadDownWasPressed()) {
            adjustActiveSpeed(-RPM_INCREMENT);
        }

        // Reset Selected Speed to 0 on D-Pad Right / Left
        if (gamepad1.dpadRightWasPressed() || gamepad1.dpadLeftWasPressed() ||
            gamepad2.dpadRightWasPressed() || gamepad2.dpadLeftWasPressed()) {
            setActiveSpeed(0.0);
        }

        // Toggle Feeder Control Mode (PID <-> POWER) on 'X' Button
        if (gamepad1.xWasPressed() || gamepad2.xWasPressed()) {
            intake.toggleFeederControlMode();
        }

        // Reverse / Set negative speed on 'B' Button
        if (gamepad1.bWasPressed() || gamepad2.bWasPressed()) {
            setActiveSpeed(-1200.0);
        }

        // Toggle UDP Plot Debugger on 'Y' Button
        if (gamepad1.yWasPressed() || gamepad2.yWasPressed()) {
            intake.setDebug(!intake.isDebugEnabled());
        }

        // Subsystem update
        intake.update();

        // Telemetry
        updateTelemetry(isShootingOverride);

        loopTimes.add(loopTimer.nanoseconds());
    }

    private void adjustActiveSpeed(double delta) {
        switch (activeSpeedIndex) {
            case 0:
                intake.setFeederTargetRPM(intake.getFeederTargetRPM() + delta);
                break;
            case 1:
                intake.setShootingTargetRPM(intake.getShootingTargetRPM() + delta);
                break;
            case 2:
                intake.setStagingTargetRPM(intake.getStagingTargetRPM() + delta);
                break;
        }
    }

    private void setActiveSpeed(double rpm) {
        switch (activeSpeedIndex) {
            case 0:
                intake.setFeederTargetRPM(rpm);
                break;
            case 1:
                intake.setShootingTargetRPM(rpm);
                break;
            case 2:
                intake.setStagingTargetRPM(rpm);
                break;
        }
    }

    private void updateTelemetry(boolean isShootingOverride) {
        telemetry.addLine("=== FEEDER PID SPEED TUNER & STAGING ===");
        telemetry.addData("Loop Frequency", "%.1f Hz", 1 / (loopTimes.getMean() / 1e9));
        telemetry.addData("UDP Debug Plotter", intake.isDebugEnabled() ? "ENABLED (192.168.43.100:7778)" : "DISABLED");

        telemetry.addLine("\n--- FEEDER STATES & PID RPM SETPOINTS ---");
        telemetry.addData("Control Mode", intake.getFeederControlMode());
        telemetry.addData("Active State Selected", ">> %s <<", SPEED_STATE_NAMES[activeSpeedIndex]);
        telemetry.addData("Shooting Override (R-Trigger)", isShootingOverride ? "ACTIVE (SHOOTING)" : "OFF (AUTO STAGING)");
        
        telemetry.addData("1. Feeding Target RPM", "%.0f RPM", intake.getFeederTargetRPM());
        telemetry.addData("2. Shooting Target RPM", "%.0f RPM", intake.getShootingTargetRPM());
        telemetry.addData("3. Staging Target RPM", "%.0f RPM", intake.getStagingTargetRPM());

        telemetry.addLine("\n--- MOTOR DIAGNOSTICS ---");
        telemetry.addData("Actual RPM", "%.0f RPM (Vel: %.1f t/s)", intake.getFeederRPM(), intake.getFeederVelocity());
        telemetry.addData("Encoder Position", "%d ticks", intake.getFeederEncoderPosition());
        telemetry.addData("Current Draw", "%.2f A", intake.getFeederCurrentAmps());

        telemetry.addLine("\n--- ALL 4 BEAM BREAK SENSORS ---");
        telemetry.addData("Beam 1 (Top Sensor 1)", intake.isBeam1Blocked() ? ">> BLOCKED <<" : "CLEAR");
        telemetry.addData("Beam 2 (Top Sensor 2)", intake.isBeam2Blocked() ? ">> BLOCKED <<" : "CLEAR");
        telemetry.addData("Beam 3 (Bottom Sensor 1)", intake.isBeam3Blocked() ? ">> BLOCKED <<" : "CLEAR");
        telemetry.addData("Beam 4 (Bottom Sensor 2)", intake.isBeam4Blocked() ? ">> BLOCKED <<" : "CLEAR");

        telemetry.addLine("\n--- STAGING LOGIC STATUS ---");
        telemetry.addData("Top Beam Status (Hold Pos)", intake.topBeamBroken() ? "BLOCKED (FEEDER HELD)" : "CLEAR");
        telemetry.addData("Bottom Beam Status (Entry Pos)", intake.bottomBeamBroken() ? "BLOCKED (STAGING ACTIVE)" : "CLEAR");

        telemetry.addLine("\n=== CONTROLS (GAMEPAD 1 & 2) ===");
        telemetry.addLine("  L / R Bumpers : Cycle Active Speed State (Feeding <-> Shooting <-> Staging)");
        telemetry.addLine("  D-Pad Up/Down : Adjust Selected Speed (+/- 100 RPM)");
        telemetry.addLine("  Right Trigger : Hold to Shoot (Forces Shooting RPM state)");
        telemetry.addLine("  X Button : Toggle Control Mode (PID <-> POWER)");
        telemetry.addLine("  B Button : Set Selected Speed to Reverse (-1200 RPM)");
        telemetry.addLine("  Y Button : Toggle UDP Debug Plotter");
        telemetry.addLine("  D-Pad R/L : Reset Selected Speed to 0 RPM");

        telemetry.update();
    }

    @Override
    public void stop() {
        if (intake != null) {
            intake.closeDebug();
            intake.stop();
        }
    }
}
