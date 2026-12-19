package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.MovingStatistics;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.commands.CommandScheduler;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Blackboard;
import org.firstinspires.ftc.teamcode.util.FlowerWedge;

import java.util.Locale;

@TeleOp(name = "TeleOp Robot Main", group = "Main")
public class TeleOp_Main extends OpMode {

    // =========================================================================
    // CONSTANTS
    // =========================================================================

    private static final double STICK_THRESHOLD = 0.15;
    private static final int RUMBLE_DURATION_MS = 1500;
    private static final double END_GAME_START_TIME_S = 90.0; // 30s remaining
    private static final double FINAL_COUNTDOWN_TIME_S = 113.0; // 7s remaining

    // =========================================================================
    // SUBSYSTEMS & HARDWARE
    // =========================================================================

    private RobotHardware robot;
    private Drivetrain drivetrain;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;
    private CommandScheduler scheduler;

    // =========================================================================
    // STATE VARIABLES
    // =========================================================================

    private Alliance.Color currentAlliance = Alliance.Color.BLUE;
    private boolean isDrivetrainEnabled = true;
    private boolean isLimelightTrackingMode = false;

    private boolean hasRumbledForEndGame = false;
    private boolean hasRumbledForFinalCountdown = false;

    // Performance diagnostics
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final MovingStatistics loopTimes = new MovingStatistics(100);

    @Override
    public void init() {
        telemetry.addData("Status", "Initializing TeleOp Main...");

        // Retrieve auto data from blackboard
        boolean hasAutoData = blackboard.containsKey(Blackboard.ROBOT_POSE_KEY);
        Object allianceObj = blackboard.getOrDefault(Blackboard.ALLIANCE_KEY, Alliance.Color.BLUE);
        if (allianceObj instanceof Alliance.Color) {
            currentAlliance = (Alliance.Color) allianceObj;
        }

        // Hardware initialization
        robot = new RobotHardware();
        robot.init(hardwareMap);

        // Subsystems initialization
        drivetrain = new Drivetrain(robot);
        intake = new Intake(robot);
        turret = new Turret(robot);
        shooter = new Shooter(robot, intake, turret);
        scheduler = new CommandScheduler(drivetrain, intake);

        scheduler.setTeleOpMode(true);

        if (hasAutoData) {
            Pose2D initialPose = (Pose2D) blackboard.getOrDefault(
                    Blackboard.ROBOT_POSE_KEY,
                    new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0)
            );
            drivetrain.setPosition(initialPose);
        } else {
            drivetrain.resetOdometry();
            gamepad1.rumble(500);
        }

        telemetry.addData("Status", "Initialization Complete");
        telemetry.addData("Alliance", currentAlliance.toString());
        telemetry.update();
    }

    @Override
    public void start() {
        matchTimer.reset();
        loopTimer.reset();

        hasRumbledForEndGame = false;
        hasRumbledForFinalCountdown = false;

        if (intake != null) {
            intake.stop();
        }
    }

    @Override
    public void loop() {
        // Clear bulk cache for Lynx modules
        if (robot != null && robot.allHubs != null) {
            for (LynxModule hub : robot.allHubs) {
                hub.clearBulkCache();
            }
        }

        // Process command scheduler
        if (scheduler != null) {
            scheduler.update();
        }

        // Handle end-game rumble alerts
        handleRumbleAlerts();

        // Process Driver and Operator inputs
        handleDriverControls();
        handleOperatorControls();

        // Periodic Subsystem Updates
        if (isDrivetrainEnabled && drivetrain != null) {
            drivetrain.update();
        }
        if (intake != null) {
            intake.update();
        }
        if (shooter != null) {
            shooter.update();
        }
        if (turret != null) {
            turret.update(drivetrain);
        }

        // Telemetry Update
        updateTelemetryReport();

        // Diagnostic timing
        loopTimes.add(loopTimer.nanoseconds());
        loopTimer.reset();
    }

    /**
     * Emergency full stop for all active robot subsystems.
     */
    private void stopAllSubsystems() {
        if (drivetrain != null) drivetrain.stop();
        if (intake != null) intake.stop();
        if (shooter != null) shooter.stop();
        if (turret != null) turret.stop();
        if (scheduler != null) scheduler.cancelAll();
    }

    /**
     * Handles Gamepad 1 (Driver controls).
     */
    private void handleDriverControls() {
        double driveY = -gamepad1.left_stick_y;
        double driveX = gamepad1.left_stick_x * 1.1;
        double turn = -gamepad1.right_stick_x;

        // Manual Driver Override for Auto Paths
        if (drivetrain != null && drivetrain.isBusy()) {
            if (Math.abs(driveY) > STICK_THRESHOLD ||
                    Math.abs(driveX) > STICK_THRESHOLD ||
                    Math.abs(turn) > STICK_THRESHOLD) {
                drivetrain.stop();
                if (scheduler != null) scheduler.cancelAll();
                telemetry.addLine("OVERRIDE: Auto Path Cancelled");
            }
        }

        // Mecanum Drivetrain control
        if (isDrivetrainEnabled && drivetrain != null && !drivetrain.isBusy()) {
            drivetrain.drive(driveY, driveX, turn);
        }

        // Toggle drivetrain active state
        if (gamepad1.startWasPressed()) {
            isDrivetrainEnabled = !isDrivetrainEnabled;
        }

        // Reset odometry pose to origin
        if (gamepad1.aWasPressed() && drivetrain != null) {
            drivetrain.resetOdometry();
        }

        // FULL STOP Button on Gamepad 1 (BACK)
        if (gamepad1.backWasPressed()) {
            stopAllSubsystems();
        }
    }

    /**
     * Handles Gamepad 2 (Operator controls).
     */
    private void handleOperatorControls() {
        // FULL STOP Button on Gamepad 2 (BACK)
        if (gamepad2.backWasPressed()) {
            stopAllSubsystems();
        }

        // --- SHOOTING CONTROL (GP2) ---
        boolean isShooting = (gamepad2.right_trigger > 0.3);
        if (shooter != null) {
            shooter.shoot(isShooting);
        }

        // --- FLOWER WEDGE LIFT CONTROL ---
        if (intake != null) {
            FlowerWedge wedge = intake.getWedgeController();
            if (wedge != null) {
                if (gamepad2.rightBumperWasPressed()) {
                    wedge.setTargetPosition(16500); // Lift Top
                }
                if (gamepad2.leftBumperWasPressed() || gamepad2.leftTriggerWasPressed()) {
                    wedge.setTargetPosition(0);     // Lift Bottom
                }
            }
        }

        // --- INTAKE POSITION PRESETS (LOW & MID ONLY) ---
        if (intake != null) {
            if (gamepad2.aWasPressed() || gamepad2.dpadDownWasPressed()) {
                intake.setIntakePosition(Intake.IntakePosition.LOW);
            }
            if (gamepad2.yWasPressed() || gamepad2.dpadLeftWasPressed()) {
                intake.setIntakePosition(Intake.IntakePosition.MID);
            }
        }

        // --- HOOD & SHOOTER CONTROLS ---
        if (shooter != null) {
            // Close Shot Preset on B button
            if (gamepad2.bWasPressed()) {
                shooter.setHoodPosition(0.50);
                shooter.setTargetRPMs(2000, 2000);
            }

            // Fine hood adjustment on D-Pad Right
            if (gamepad2.dpadRightWasPressed()) {
                shooter.incrementHoodPosition(0.01);
            }
        }

        // --- TURRET & LIMELIGHT VISION TRACKING ---
        if (turret != null) {
            // Toggle Limelight tracking mode using Gamepad 2 Start or Options
            if (gamepad2.startWasPressed() || gamepad2.optionsWasPressed()) {
                isLimelightTrackingMode = !isLimelightTrackingMode;
                if (isLimelightTrackingMode) {
                    turret.startLimelightTracking();
                } else {
                    turret.setControlMode(Turret.ControlMode.MANUAL);
                }
            }

            if (!isLimelightTrackingMode) {
                // Manual Turret control with Right Stick X
                double turretStick = gamepad2.right_stick_x;
                if (Math.abs(turretStick) > 0.05) {
                    turret.setManualPower(turretStick * 0.5);
                } else {
                    turret.setManualPower(0.0);
                }
            }
        }
    }

    /**
     * Handles end-game gamepad rumble notifications.
     */
    private void handleRumbleAlerts() {
        double elapsed = matchTimer.seconds();

        if (!hasRumbledForEndGame && elapsed >= END_GAME_START_TIME_S) {
            gamepad1.rumble(RUMBLE_DURATION_MS);
            gamepad2.rumble(RUMBLE_DURATION_MS);
            hasRumbledForEndGame = true;
        }

        if (!hasRumbledForFinalCountdown && elapsed >= FINAL_COUNTDOWN_TIME_S) {
            gamepad1.rumble(RUMBLE_DURATION_MS);
            gamepad2.rumble(RUMBLE_DURATION_MS);
            hasRumbledForFinalCountdown = true;
        }
    }

    /**
     * Reports full robot telemetry on every loop.
     */
    private void updateTelemetryReport() {
        double avgLoopMs = loopTimes.getMean() / 1.0e6;
        double timeRemaining = Math.max(0.0, 120.0 - matchTimer.seconds());

        telemetry.addData("Status", "Run Time: " + matchTimer);
        telemetry.addData("Match Time Remaining", String.format(Locale.US, "%.1f s", timeRemaining));
        telemetry.addData("Alliance Color", currentAlliance.toString());
        telemetry.addData("Loop Rate", String.format(Locale.US, "%.2f ms (%.0f Hz)", avgLoopMs, 1000.0 / Math.max(0.1, avgLoopMs)));
        telemetry.addData("Drivetrain Active", isDrivetrainEnabled ? "YES" : "NO (Press START on G1)");

        // --- DRIVETRAIN & ODOMETRY ---
        telemetry.addLine("\n--- DRIVETRAIN & ODOMETRY ---");
        if (drivetrain != null) {
            Pose2D pose = drivetrain.getPose();
            if (pose != null) {
                telemetry.addData("Odometry Position (X, Y)", "%.2f in, %.2f in", pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH));
                telemetry.addData("Odometry Heading", "%.2f deg", pose.getHeading(AngleUnit.DEGREES));
            }
            telemetry.addData("Pathing Busy", drivetrain.isBusy() ? "YES (AUTO PATH)" : "NO (MANUAL CONTROL)");
        }

        // --- INTAKE & FEEDER ---
        telemetry.addLine("\n--- INTAKE & FEEDER ---");
        if (intake != null) {
            telemetry.addData("Intake Servo Pos", "%.3f", intake.getIntakePositionTicks());
            telemetry.addData("Intake Position Preset", intake.getIntakePosition());
            telemetry.addData("Intake Control Mode", intake.getIntakeControlMode());
            telemetry.addData("Intake RPM (Target / Actual)", "%.0f / %.0f", intake.getIntakeTargetRPM(), intake.getIntakeRPM());
            telemetry.addData("Feeder RPM (Target / Actual)", "%.0f / %.0f", intake.getFeederTargetRPM(), intake.getFeederRPM());
            telemetry.addData("Beam Break Status", intake.topBeamBroken() ? "BLOCKED (FEEDER STOPPED)" : "CLEAR");
        }

        // --- SHOOTER & HOOD ---
        telemetry.addLine("\n--- SHOOTER & HOOD ---");
        if (shooter != null) {
            telemetry.addData("Shooter Control Mode", shooter.getControlMode());
            telemetry.addData("Shooter 1 RPM", "%.0f (Target: %.0f)", shooter.getShooter1RPM(), shooter.getShooter1TargetRPM());
            telemetry.addData("Shooter 2 RPM", "%.0f (Target: %.0f)", shooter.getShooter2RPM(), shooter.getShooter2TargetRPM());
            telemetry.addData("Hood Servo Pos", "%.4f", shooter.getHoodPosition());
        }

        // --- FLOWER WEDGE LIFT ---
        telemetry.addLine("\n--- FLOWER WEDGE LIFT ---");
        if (intake != null) {
            FlowerWedge wedge = intake.getWedgeController();
            if (wedge != null) {
                telemetry.addData("Lift Position", "%d / Target: %d", wedge.getLiftPosition(), wedge.getTargetPosition());
                telemetry.addData("Bottom Limit Switch", wedge.isBottomLimitPressed() ? "PRESSED" : "RELEASED");
            }
        }

        // --- TURRET & LIMELIGHT 3A ---
        telemetry.addLine("\n--- TURRET & LIMELIGHT 3A ---");
        if (turret != null) {
            telemetry.addData("Turret Control Mode", turret.getControlMode());
            telemetry.addData("Turret Encoder Pos", "%d ticks", turret.getTurretPosition());
            telemetry.addData("Limelight Tracking Mode", isLimelightTrackingMode ? "ACTIVE" : "OFF");
            if (robot != null && robot.limelight != null) {
                LLResult result = robot.limelight.getLatestResult();
                telemetry.addData("Limelight Target Found", (result != null && result.isValid()) ? "YES" : "NO / SEARCHING");
                if (result != null && result.isValid()) {
                    telemetry.addData("  > tx / ty", "%.2f deg / %.2f deg", result.getTx(), result.getTy());
                }
            }
        }

        displayControlsTelemetry();
    }

    private void displayControlsTelemetry() {
        telemetry.addLine("\n=== GAMEPAD 1 (DRIVER CONTROLS) ===");
        telemetry.addLine("  Left Stick Y/X: Drive / Strafe | Right Stick X: Turn");
        telemetry.addLine("  A Button: Reset Odometry Pose | START: Toggle Drivetrain Active");
        telemetry.addLine("  BACK Button: FULL STOP (All Subsystems)");

        telemetry.addLine("\n=== GAMEPAD 2 (OPERATOR CONTROLS) ===");
        telemetry.addLine("  Right Trigger: Hold to SHOOT / FEED");
        telemetry.addLine("  A / Y (or D-Pad D/L): Intake Servo Presets (LOW / MID)");
        telemetry.addLine("  B Button: Close Shot Preset (Hood 0.50 & 2000 RPM)");
        telemetry.addLine("  Right Bumper / Left Bumper: Lift Presets (TOP / BOTTOM)");
        telemetry.addLine("  D-Pad Right: Fine Hood Position Adjust (+0.01)");
        telemetry.addLine("  START / OPTIONS: Toggle Limelight 3A Vision Tracking Mode");
        telemetry.addLine("  Right Stick X: Manual Turret Rotation (when vision tracking OFF)");
        telemetry.addLine("  BACK Button: FULL STOP (All Subsystems)");
    }

    @Override
    public void stop() {
        stopAllSubsystems();
    }
}
