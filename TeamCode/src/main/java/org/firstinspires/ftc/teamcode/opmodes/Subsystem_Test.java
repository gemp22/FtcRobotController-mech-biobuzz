package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.MovingStatistics;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.FlowerWedge;

import java.util.Locale;

@Utility(name = "Subsystem Test")
public class Subsystem_Test extends OpMode {

    // =========================================================================
    // ENUMS & CONSTANTS
    // =========================================================================

    public enum PlotTarget {
        OFF("OFF / NONE"),
        INTAKE_AND_FEEDER("INTAKE & FEEDER PIDs"),
        SHOOTER_FLYWHEELS("SHOOTER FLYWHEELS PIDs"),
        FLOWER_WEDGE("FLOWER WEDGE LIFT PID"),
        TURRET("TURRET / LIMELIGHT PID"),
        ALL("ALL PIDs ACTIVE");

        private final String displayName;

        PlotTarget(String displayName) {
            this.displayName = displayName;
        }

        public String getDisplayName() {
            return displayName;
        }
    }

    // =========================================================================
    // SUBSYSTEMS & HARDWARE
    // =========================================================================

    private RobotHardware robot;
    private Drivetrain drivetrain;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;

    // =========================================================================
    // STATE VARIABLES
    // =========================================================================

    private PlotTarget activePlotTarget = PlotTarget.OFF;
    private boolean isDrivetrainEnabled = true;
    private boolean isLimelightTrackingMode = false;

    // Performance diagnostics
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final MovingStatistics loopTimes = new MovingStatistics(100);

    @Override
    public void init() {
        telemetry.addData("Status", "Initializing Full Bot Subsystem Tester...");

        robot = new RobotHardware();
        robot.init(hardwareMap);

        drivetrain = new Drivetrain(robot);
        intake = new Intake(robot);
        shooter = new Shooter(robot, intake);
        turret = new Turret(robot);

        loopTimer.reset();
        telemetry.addData("Status", "Initialization Complete");
    }

    @Override
    public void loop() {
        // Clear bulk cache for Lynx modules
        if (robot != null && robot.allHubs != null) {
            for (LynxModule hub : robot.allHubs) {
                hub.clearBulkCache();
            }
        }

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
            turret.update();
        }

        // Telemetry Update
        updateTelemetryReport();

        // Diagnostic timing
        loopTimes.add(loopTimer.nanoseconds());
        loopTimer.reset();
    }

    /**
     * Cycles through which PID controller is active for Live Plotting & Live Tuning.
     */
    private void cyclePlotTarget() {
        int nextIndex = (activePlotTarget.ordinal() + 1) % PlotTarget.values().length;
        activePlotTarget = PlotTarget.values()[nextIndex];

        boolean intakePlot = (activePlotTarget == PlotTarget.INTAKE_AND_FEEDER ||
                activePlotTarget == PlotTarget.FLOWER_WEDGE ||
                activePlotTarget == PlotTarget.ALL);

        boolean shooterPlot = (activePlotTarget == PlotTarget.SHOOTER_FLYWHEELS ||
                activePlotTarget == PlotTarget.ALL);

        if (intake != null) intake.setDebug(intakePlot);
        if (shooter != null) shooter.setDebug(shooterPlot);
    }

    /**
     * Handles all inputs from Gamepad 1 (Driver controls).
     */
    private void handleDriverControls() {
        // Mecanum / Arcade Drivetrain control
        if (isDrivetrainEnabled && drivetrain != null) {
            drivetrain.drive(
                    -gamepad1.left_stick_y,
                    gamepad1.left_stick_x * 1.1,
                    -gamepad1.right_stick_x
            );
        }

        // Toggle drivetrain active state
        if (gamepad1.startWasPressed()) {
            isDrivetrainEnabled = !isDrivetrainEnabled;
        }

        // Shoot override / feeding trigger (Right Trigger)
        boolean isShooting = (gamepad1.right_trigger > 0.3);
        if (shooter != null) {
            shooter.shoot(isShooting);
        }

        // Intake position presets (Gamepad 1)
        if (intake != null) {
            if (gamepad1.bWasPressed()) intake.setIntakePosition(Intake.IntakePosition.LOW);
            if (gamepad1.xWasPressed()) intake.setIntakePosition(Intake.IntakePosition.UP);
            if (gamepad1.yWasPressed()) intake.setIntakePosition(Intake.IntakePosition.MID);
        }

        // Cycle UDP Live Plotter & PID Tuning Target (Gamepad 1 Back)
        if (gamepad1.backWasPressed()) {
            cyclePlotTarget();
        }
    }

    /**
     * Handles all inputs from Gamepad 2 (Operator controls & PID Tuning).
     */
    private void handleOperatorControls() {
        // Cycle UDP Live Plotter & PID Tuning Target (Gamepad 2 Back)
        if (gamepad2.backWasPressed()) {
            cyclePlotTarget();
        }

        // --- FLOWER WEDGE LIFT CONTROL ---
        if (intake != null) {
            FlowerWedge wedge = intake.getWedgeController();
            if (wedge != null) {
                // Bypass limit switch and 0-tick boundary when holding Left Trigger or Left Bumper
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
        }

        // --- HOOD & INTAKE SERVO MANUAL STICK ADJUSTMENTS ---
        if (shooter != null) {
            double hoodStick = -gamepad2.right_stick_y;
            if (Math.abs(hoodStick) > 0.05) {
                shooter.incrementHoodPosition(hoodStick * 0.005);
            }
        }

        // --- TURRET & LIMELIGHT VISION TRACKING ---
        if (turret != null) {
            // Toggle Limelight tracking mode using Gamepad 2 Start
            if (gamepad2.startWasPressed()) {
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

        // --- LIVE PID TUNING vs PRESET BUTTONS ---
        if (activePlotTarget != PlotTarget.OFF && activePlotTarget != PlotTarget.ALL) {
            handlePidTuning();
        } else {
            // Standard Preset Controls when no single PID is actively targeted for tuning
            if (shooter != null) {
                if (gamepad2.bWasPressed()) shooter.setHoodPosition(0.50); // CLOSE
                if (gamepad2.yWasPressed()) shooter.setHoodPosition(1.00); // MAX
                if (gamepad2.xWasPressed()) shooter.setHoodPosition(0.44); // MID
                if (gamepad2.aWasPressed()) shooter.setHoodPosition(0.38); // FAR
                if (gamepad2.dpadRightWasPressed()) shooter.incrementHoodPosition(0.01);
                if (gamepad2.dpadLeftWasPressed()) shooter.incrementHoodPosition(-0.01);
            }

            if (intake != null) {
                if (gamepad2.dpadUpWasPressed()) intake.incrementIntakePosition(0.05);
                if (gamepad2.dpadDownWasPressed()) intake.incrementIntakePosition(-0.05);
            }
        }
    }

    /**
     * Tunes the currently targeted PID controller live using Gamepad 2 controls.
     */
    private void handlePidTuning() {
        switch (activePlotTarget) {
            case INTAKE_AND_FEEDER:
                if (intake != null) {
                    if (gamepad2.dpadUpWasPressed()) intake.incrementP(0.0001, -1);
                    if (gamepad2.dpadDownWasPressed()) intake.incrementP(-0.0001, -1);
                    if (gamepad2.dpadRightWasPressed()) intake.incrementI(0.0001, -1);
                    if (gamepad2.dpadLeftWasPressed()) intake.incrementI(-0.0001, -1);
                    if (gamepad2.bWasPressed()) intake.incrementD(0.0001, -1);
                    if (gamepad2.aWasPressed()) intake.incrementD(-0.0001, -1);
                    if (gamepad2.yWasPressed()) intake.incrementF(0.01, -1);
                    if (gamepad2.xWasPressed()) intake.incrementF(-0.01, -1);
                }
                break;

            case SHOOTER_FLYWHEELS:
                if (shooter != null) {
                    if (gamepad2.dpadUpWasPressed()) shooter.incrementP(0.0001, -1);
                    if (gamepad2.dpadDownWasPressed()) shooter.incrementP(-0.0001, -1);
                    if (gamepad2.dpadRightWasPressed()) shooter.incrementI(0.0001, -1);
                    if (gamepad2.dpadLeftWasPressed()) shooter.incrementI(-0.0001, -1);
                    if (gamepad2.bWasPressed()) shooter.incrementD(0.0001, -1);
                    if (gamepad2.aWasPressed()) shooter.incrementD(-0.0001, -1);
                    if (gamepad2.yWasPressed()) shooter.incrementF(0.01, -1);
                    if (gamepad2.xWasPressed()) shooter.incrementF(-0.01, -1);
                }
                break;

            case FLOWER_WEDGE:
                if (intake != null) {
                    FlowerWedge wedge = intake.getWedgeController();
                    if (wedge != null) {
                        if (gamepad2.dpadUpWasPressed()) wedge.incrementP(0.00001);
                        if (gamepad2.dpadDownWasPressed()) wedge.incrementP(-0.00001);
                        if (gamepad2.dpadRightWasPressed()) wedge.incrementI(0.0001);
                        if (gamepad2.dpadLeftWasPressed()) wedge.incrementI(-0.0001);
                        if (gamepad2.bWasPressed()) wedge.incrementD(0.000001);
                        if (gamepad2.aWasPressed()) wedge.incrementD(-0.000001);
                        if (gamepad2.yWasPressed()) wedge.incrementF(0.001);
                        if (gamepad2.xWasPressed()) wedge.incrementF(-0.001);
                    }
                }
                break;

            case TURRET:
                if (turret != null) {
                    if (isLimelightTrackingMode) {
                        if (gamepad2.dpadUpWasPressed()) turret.incrementLimelightKP(0.001);
                        if (gamepad2.dpadDownWasPressed()) turret.incrementLimelightKP(-0.001);
                        if (gamepad2.dpadRightWasPressed()) turret.incrementLimelightKD(0.0005);
                        if (gamepad2.dpadLeftWasPressed()) turret.incrementLimelightKD(-0.0005);
                    } else {
                        if (gamepad2.dpadUpWasPressed()) turret.incrementP(0.00005);
                        if (gamepad2.dpadDownWasPressed()) turret.incrementP(-0.00005);
                        if (gamepad2.dpadRightWasPressed()) turret.incrementI(0.00002);
                        if (gamepad2.dpadLeftWasPressed()) turret.incrementI(-0.00002);
                        if (gamepad2.bWasPressed()) turret.incrementD(0.00002);
                        if (gamepad2.aWasPressed()) turret.incrementD(-0.00002);
                        if (gamepad2.yWasPressed()) turret.incrementF(0.0005);
                        if (gamepad2.xWasPressed()) turret.incrementF(-0.0005);
                    }
                }
                break;

            default:
                break;
        }
    }

    /**
     * Reports full robot telemetry on every loop, along with active PID target & tuning status.
     */
    private void updateTelemetryReport() {
        double avgLoopMs = loopTimes.getMean() / 1.0e6;
        telemetry.addData("Status", "FULL BOT TESTING MODE");
        telemetry.addData("Loop Time", String.format(Locale.US, "%.2f ms (%.0f Hz)", avgLoopMs, 1000.0 / Math.max(0.1, avgLoopMs)));
        telemetry.addData("Drivetrain Active", isDrivetrainEnabled ? "YES" : "NO (Press START on G1)");

        displayActivePidTelemetry();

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
            telemetry.addData("Beam Break Status", intake.beamBroken() ? "BLOCKED (FEEDER STOPPED)" : "CLEAR");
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

    private void displayActivePidTelemetry() {
        telemetry.addLine("\n==============================================");
        telemetry.addData(">>> ACTIVE PID TARGET & UDP PLOTTER <<<", "[ %s ]", activePlotTarget.getDisplayName());

        switch (activePlotTarget) {
            case INTAKE_AND_FEEDER:
                if (intake != null) {
                    if (intake.getIntakePID() != null) {
                        telemetry.addData("Intake RPM (Target / Actual)", "%.0f / %.0f", intake.getIntakeTargetRPM(), intake.getIntakeRPM());
                        telemetry.addData("Intake PIDF Coefficients", "P: %.5f | I: %.5f | D: %.5f | F: %.5f",
                                intake.getIntakePID().getP(), intake.getIntakePID().getI(), intake.getIntakePID().getD(), intake.getIntakePID().getF());
                    }
                    if (intake.getFeederPID() != null) {
                        telemetry.addData("Feeder RPM (Target / Actual)", "%.0f / %.0f", intake.getFeederTargetRPM(), intake.getFeederRPM());
                        telemetry.addData("Feeder PIDF Coefficients", "P: %.5f | I: %.5f | D: %.5f | F: %.5f",
                                intake.getFeederPID().getP(), intake.getFeederPID().getI(), intake.getFeederPID().getD(), intake.getFeederPID().getF());
                    }
                }
                break;

            case SHOOTER_FLYWHEELS:
                if (shooter != null) {
                    if (shooter.flyWheel1 != null) {
                        telemetry.addData("Shooter 1 RPM (Target / Actual)", "%.0f / %.0f", shooter.getShooter1TargetRPM(), shooter.getShooter1RPM());
                        telemetry.addData("Shooter 1 PIDF Coefficients", "P: %.5f | I: %.5f | D: %.5f | F: %.5f",
                                shooter.flyWheel1.getkP(), shooter.flyWheel1.getkI(), shooter.flyWheel1.getkD(), shooter.flyWheel1.getkF());
                    }
                    if (shooter.flyWheel2 != null) {
                        telemetry.addData("Shooter 2 RPM (Target / Actual)", "%.0f / %.0f", shooter.getShooter2TargetRPM(), shooter.getShooter2RPM());
                        telemetry.addData("Shooter 2 PIDF Coefficients", "P: %.5f | I: %.5f | D: %.5f | F: %.5f",
                                shooter.flyWheel2.getkP(), shooter.flyWheel2.getkI(), shooter.flyWheel2.getkD(), shooter.flyWheel2.getkF());
                    }
                }
                break;

            case FLOWER_WEDGE:
                if (intake != null) {
                    FlowerWedge wedge = intake.getWedgeController();
                    if (wedge != null) {
                        telemetry.addData("Lift Position (Target / Actual)", "%d / %d", wedge.getTargetPosition(), wedge.getLiftPosition());
                        telemetry.addData("Lift PIDF Coefficients", "P: %.6f | I: %.5f | D: %.6f | F: %.5f",
                                wedge.getkP(), wedge.getkI(), wedge.getkD(), wedge.getkF());
                    }
                }
                break;

            case TURRET:
                if (turret != null) {
                    telemetry.addData("Turret Pos (Target / Actual)", "%d / %d", turret.getTargetPosition(), turret.getTurretPosition());
                    if (isLimelightTrackingMode) {
                        telemetry.addData("Limelight PD Coefficients", "KP: %.4f | KD: %.4f | Deadband: %.1f deg",
                                turret.getLimelightKP(), turret.getLimelightKD(), turret.getLimelightDeadbandDeg());
                    } else {
                        telemetry.addData("Turret PIDF Coefficients", "P: %.5f | I: %.5f | D: %.5f | F: %.5f",
                                turret.getkP(), turret.getkI(), turret.getkD(), turret.getkF());
                    }
                }
                break;

            case ALL:
                telemetry.addLine("All PID plotters are streaming to UDP.");
                break;

            case OFF:
            default:
                telemetry.addLine("Live Plotter is OFF (Press G2 BACK to cycle PID targets).");
                break;
        }
        telemetry.addLine("==============================================");
    }

    private void displayControlsTelemetry() {
        telemetry.addLine("\n=== GAMEPAD 1 (DRIVER CONTROLS) ===");
        telemetry.addLine("  Left Stick Y/X: Drive / Strafe | Right Stick X: Turn");
        telemetry.addLine("  Right Trigger: Hold to SHOOT / FEED");
        telemetry.addLine("  B / X / Y: Deploy Intake Servo Presets (LOW / UP / MID)");
        telemetry.addLine("  START: Toggle Drivetrain Active | BACK: Cycle PID Plotter Target");

        telemetry.addLine("\n=== GAMEPAD 2 (OPERATOR / TUNER CONTROLS) ===");
        telemetry.addLine("  BACK: Cycle PID Target / Plotter [" + activePlotTarget.getDisplayName() + "]");
        if (activePlotTarget != PlotTarget.OFF && activePlotTarget != PlotTarget.ALL) {
            telemetry.addLine("  PID TUNING MODE ACTIVE:");
            telemetry.addLine("    DPAD U/D: P +/- | DPAD R/L: I +/- | B/A: D +/- | Y/X: F +/-");
        } else {
            telemetry.addLine("  B / Y / X / A: Hood Presets (CLOSE: 0.50 / MAX: 1.00 / MID: 0.44 / FAR: 0.38)");
            telemetry.addLine("  D-Pad U/D: Step Intake Servo Position (+/- 0.05)");
        }
        telemetry.addLine("  Left Stick Y: Flower Wedge Manual Power");
        telemetry.addLine("  Hold L-Trigger / L-Bumper: Bypass Lift Limit Switch");
        telemetry.addLine("  R-Bumper / R-Trigger: Lift Presets (TOP / BOTTOM)");
        telemetry.addLine("  Right Stick Y: Direct Hood Position Adjust");
        telemetry.addLine("  START: Toggle Limelight 3A Vision Tracking Mode");
        telemetry.addLine("  Right Stick X: Manual Turret Rotation (when vision tracking OFF)");
    }
}
