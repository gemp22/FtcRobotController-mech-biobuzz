package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.MovingStatistics;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.FieldSimulator;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.LimelightClusterTracker;

@Utility(name = "TeleOp Turret Limelight & Position  Test")
public class TeleOp_TurretClusterTest extends OpMode {

    private Drivetrain drivetrain;
    private Turret turret;
    private Intake intake;
    private FieldSimulator fieldSimulator;
    private RobotHardware robot;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final MovingStatistics loopTimes = new MovingStatistics(100);

    // Turret PIDF increments
    private static final double TURRET_P_INCREMENT = 0.001;
    private static final double TURRET_I_INCREMENT = 0.00002;
    private static final double TURRET_D_INCREMENT = 0.0001;
    private static final double TURRET_F_INCREMENT = 0.001;

    private enum DebugMode {
        OFF,
        TURRET_DEBUG,
        FIELD_SIM
    }
    private DebugMode currentDebugMode = DebugMode.OFF;

    @Override
    public void init() {
        telemetry.addData("Status", "Initializing Turret Cluster & Position Test...");

        robot = new RobotHardware();
        robot.init(hardwareMap);
        drivetrain = new Drivetrain(robot);
        drivetrain.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
        turret = new Turret(robot);
        turret.getClusterTracker().setDebug(true); // Print every Limelight result to the log
        intake = new Intake(robot);
        fieldSimulator = new FieldSimulator();

        if (robot.frontRightDrive != null) {
            robot.frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        telemetry.addLine("--- Turret Test Controls ---");
        telemetry.addLine("G1 Left Stick: Drive | G1 Right Stick: Turn");
        telemetry.addLine("G1 X: Turret MANUAL mode");
        telemetry.addLine("G1 A: Start Limelight DETECTING");
        telemetry.addLine("G1 B: Track BLUE Alliance (LIMELIGHT_TRACKING)");
        telemetry.addLine("G1 Y: Track RED Alliance (LIMELIGHT_TRACKING)");
        telemetry.addLine("G1 Right Bumper: Start ODO_TRACKING (Aim at Hive via Odom)");
        telemetry.addLine("G1 Left Bumper: Set Intake Position UP");
        telemetry.addLine("G1/G2 Back/Share: Toggle Debug Mode (OFF -> TURRET_DEBUG -> FIELD_SIM)");
        telemetry.addLine("G2 D-Pad Up/Down: Tune Kf (+/-0.01) | D-Pad Left/Right: Tune Kv (+/-0.0005)");
        telemetry.addLine("G2 Y/A: Tune P | X/B: Tune I | R-Bump/Trig: Tune D | L-Bump/Trig: Tune F");
        telemetry.addLine("G2 back/start : FF Deadband -/+ 0.5°");
        telemetry.addLine("G2 Left Stick (Polar): Aim Turret (Up=0°, Left=-90°, Right=90°, Down=180°)");
        telemetry.update();
    }

    @Override
    public void start() {
        intake.setIntakePosition(Intake.IntakePosition.UP);
        setDebugMode(DebugMode.OFF);
    }

    @Override
    public void loop() {
        loopTimer.reset();

        for (LynxModule module : robot.allHubs) {
            module.clearBulkCache();
        }

        // 1. Update Subsystems
        drivetrain.update();
        turret.update(drivetrain);
        intake.update();
        if (fieldSimulator != null) {
            fieldSimulator.update(drivetrain);
        }

        // 2. Handle Controls
        handleControls();

        // 3. Telemetry
        updateTelemetry();

        loopTimes.add(loopTimer.nanoseconds());
    }

    private void handleControls() {
        // Drivetrain control
        drivetrain.drive(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );

        // Gamepad 1: Control Modes & Limelight Tracking & Intake UP
        if (gamepad1.xWasPressed()) {
            turret.setControlMode(Turret.ControlMode.MANUAL);
            turret.setPower(0);
        }
        if (gamepad1.aWasPressed()) {
            turret.startLimelightDetecting();
            turret.setControlMode(Turret.ControlMode.LIMELIGHT_TRACKING);
        }
        if (gamepad1.bWasPressed()) {
            turret.setAllianceToTrack(Alliance.Color.BLUE);
            turret.startLimelightTracking();
            turret.setControlMode(Turret.ControlMode.LIMELIGHT_TRACKING);
        }
        if (gamepad1.yWasPressed()) {
            turret.setAllianceToTrack(Alliance.Color.RED);
            turret.startLimelightTracking();
            turret.setControlMode(Turret.ControlMode.LIMELIGHT_TRACKING);
        }
        if (gamepad1.leftBumperWasPressed()) {
            intake.setIntakePosition(Intake.IntakePosition.UP);
        }
        if (gamepad1.rightBumperWasPressed()) {
            turret.startOdoTracking();
        }

        // Toggle Debug Mode (OFF -> TURRET_DEBUG -> FIELD_SIM)
        if (gamepad1.backWasPressed() || gamepad2.backWasPressed()) {
            int nextOrdinal = (currentDebugMode.ordinal() + 1) % DebugMode.values().length;
            setDebugMode(DebugMode.values()[nextOrdinal]);
        }

        // Gamepad 2: Turret PIDFV Tuning (D-Pad U/D for Kf, D-Pad R/L for Kv)
        if (gamepad2.dpadUpWasPressed()) turret.incrementKf(0.01);
        if (gamepad2.dpadDownWasPressed()) turret.incrementKf(-0.01);
        if (gamepad2.dpadRightWasPressed()) turret.incrementKv(0.001);
        if (gamepad2.dpadLeftWasPressed()) turret.incrementKv(-0.001);

        // Gamepad 2: Turret PID Tuning (Y/A for P, X/B for I, R-Bump/Trig for D, L-Bump/Trig for F)
        if (gamepad2.yWasPressed()) turret.incrementP(TURRET_P_INCREMENT);
        if (gamepad2.aWasPressed()) turret.incrementP(-TURRET_P_INCREMENT);
        if (gamepad2.xWasPressed()) turret.incrementI(TURRET_I_INCREMENT);
        if (gamepad2.bWasPressed()) turret.incrementI(-TURRET_I_INCREMENT);
        if (gamepad2.rightBumperWasPressed()) turret.incrementD(TURRET_D_INCREMENT);
        if (gamepad2.rightTriggerWasPressed()) turret.incrementD(-TURRET_D_INCREMENT);
        if (gamepad2.leftBumperWasPressed()) turret.incrementF(TURRET_F_INCREMENT);
        if (gamepad2.leftTriggerWasPressed()) turret.incrementF(-TURRET_F_INCREMENT);

        if (gamepad2.startWasPressed()) {
            turret.incrementFeedforwardDeadband(0.5);
        }

        double stickX = gamepad2.left_stick_x;
        double stickY = -gamepad2.left_stick_y;
        double mag = Math.hypot(stickX, stickY);
        if (mag > 0.2) {
            double angleRad = Math.atan2(stickX, stickY);
            double targetDeg = Math.toDegrees(angleRad);
            turret.setTargetPosition(targetDeg);
        }
    }

    private void updateTelemetry() {
        telemetry.addData("Loop (Hz)", "%.1f", 1 / (loopTimes.getMean() / 1e9));
        telemetry.addData("Drivetrain Busy", drivetrain.isBusy());
        telemetry.addData("Debug Mode", currentDebugMode.toString());
        telemetry.addData("UDP Debug Plotter", turret.isDebugEnabled() ? "ACTIVE (192.168.43.100:7778)" : "OFF");

        Pose2D pose = drivetrain.getPose();
        telemetry.addData("Robot Pose", "X: %.1f in | Y: %.1f in | H: %.1f°",
                pose.getX(DistanceUnit.INCH),
                pose.getY(DistanceUnit.INCH),
                pose.getHeading(AngleUnit.DEGREES));

        telemetry.addData("Turret Control Mode", turret.getControlMode());
        if (turret.getControlMode() == Turret.ControlMode.ODO_TRACKING) {
            double distToHive = drivetrain.getDistanceFromHive(turret.getAllianceToTrack());
            telemetry.addData("Distance to Hive", "%.1f inches", distToHive);
        }
        telemetry.addData("Turret Current Pos", "%.1f deg (%d ticks)", turret.getTurretPosition(), (int)Math.round(turret.getTurretPosition() * 83.43));
        telemetry.addData("Turret Target Pos", "%.1f deg (%d ticks)", turret.getTargetPosition(), (int)Math.round(turret.getTargetPosition() * 83.43));
        telemetry.addData("Turret At Target?", turret.atTarget());
        telemetry.addData("Turret PIDFV", "P:%.6f, I:%.6f, D:%.7f, Kf:%.4f, Kv:%.4f",
                turret.getP(), turret.getI(), turret.getD(), turret.getKf(), turret.getKv());
        telemetry.addData("Turret FF Deadband", "%.1f deg", turret.getFeedforwardDeadband());

        telemetry.addData("Intake Position Preset", intake.getIntakePosition());

        LimelightClusterTracker tracker = turret.getClusterTracker();
        if (tracker != null) {
            telemetry.addData("Tracker Mode", tracker.getMode());
            telemetry.addData("Tracked Alliance", tracker.getTrackedAlliance());

            switch (tracker.getMode()) {
                case DETECTING:
                    LimelightClusterTracker.DetectionResult detection = tracker.getDetectionResult();
                    telemetry.addData("Detected Alliance", detection.getAlliance());
                    telemetry.addData("Detected Quadrant", detection.getQuadrant());
                    telemetry.addData("Confident?", detection.isConfident());
                    break;
                case TRACKING:
                    LimelightClusterTracker.ClusterPositionResult pos = tracker.getClusterPosition();
                    telemetry.addData("Cluster Valid", pos.isValid());
                    telemetry.addData("Cluster TX (deg)", "%.2f", pos.getTx());
                    telemetry.addData("Cluster Dist (inch)", "%.2f", pos.getDistanceInches());
                    telemetry.addData("Upward Cluster", tracker.getUpwardCluster());
                    break;
                case OFF:
                default:
                    telemetry.addLine("Tracker is OFF.");
                    break;
            }
        } else {
            telemetry.addLine("ERROR: Limelight hardware not found!");
        }

        telemetry.update();
    }

    private void setDebugMode(DebugMode mode) {
        currentDebugMode = mode;
        turret.setDebug(false);
        if (fieldSimulator != null) {
            fieldSimulator.setActive(false);
        }

        switch (mode) {
            case OFF:
                break;
            case TURRET_DEBUG:
                turret.setDebug(true);
                break;
            case FIELD_SIM:
                if (fieldSimulator != null) {
                    fieldSimulator.setActive(true);
                }
                break;
        }
    }

    @Override
    public void stop() {
        drivetrain.stop();
        turret.stop();
        intake.stop();
        turret.closeDebug();
        if (fieldSimulator != null) {
            fieldSimulator.setActive(false);
        }
    }
}
