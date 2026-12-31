package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.LimelightClusterTracker;

@Utility(name = "TeleOp Limelight Cluster Test")
public class TeleOp_LimelightClusterTest extends OpMode {

    private Drivetrain drivetrain;

    private Intake intake;
    private LimelightClusterTracker clusterTracker;

    @Override
    public void init() {
        telemetry.addData("Status", "Initializing Limelight Cluster Tracker Test...");

        RobotHardware robot = new RobotHardware();
        robot.init(hardwareMap);
        drivetrain = new Drivetrain(robot);
        intake = new Intake(robot);

        clusterTracker = new LimelightClusterTracker(robot.limelight);
        clusterTracker.setDebug(true); // Print every result to the log
        robot.limelight.start();

        telemetry.addLine("--- Limelight Cluster Test Controls ---");
        telemetry.addLine("Left Stick: Drive | Right Stick: Turn");
        telemetry.addLine("X: Turn Tracker OFF");
        telemetry.addLine("A: Start DETECTING (Pipeline 0)");
        telemetry.addLine("B: Track BLUE Alliance (Pipeline 1)");
        telemetry.addLine("Y: Track RED Alliance (Pipeline 2)");
        telemetry.addLine("Left Bumper: Set Intake Position UP");
        telemetry.update();
    }

    @Override
    public void start() {
        intake.setIntakePosition(Intake.IntakePosition.UP);
    }

    @Override
    public void loop() {
        // 1. Update Subsystems
        drivetrain.update();
        if (clusterTracker != null) {
            clusterTracker.update();
        }

        // 2. Handle Controls
        handleControls();

        // 3. Telemetry
        updateTelemetry();
    }

    private void handleControls() {
        // Drivetrain control
        drivetrain.drive(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );

        // Tracker mode control
        if (clusterTracker != null) {
            if (gamepad1.xWasPressed()) {
                clusterTracker.setMode(LimelightClusterTracker.Mode.OFF);
            }
            if (gamepad1.aWasPressed()) {
                clusterTracker.startDetecting();
            }
            if (gamepad1.bWasPressed()) {
                clusterTracker.setAllianceToTrack(Alliance.Color.BLUE);
            }
            if (gamepad1.yWasPressed()) {
                clusterTracker.setAllianceToTrack(Alliance.Color.RED);
            }
        }

        if (gamepad1.leftBumperWasPressed() && intake != null) {
            intake.setIntakePosition(Intake.IntakePosition.UP);
        }
    }

    private void updateTelemetry() {
        telemetry.addData("Drivetrain Busy", drivetrain.isBusy());

        if (clusterTracker != null) {
            telemetry.addData("Tracker Mode", clusterTracker.getMode());
            telemetry.addData("Tracked Alliance", clusterTracker.getTrackedAlliance());

            switch (clusterTracker.getMode()) {
                case DETECTING:
                    LimelightClusterTracker.DetectionResult detection = clusterTracker.getDetectionResult();
                    telemetry.addData("Detected Alliance", detection.getAlliance());
                    telemetry.addData("Detected Quadrant", detection.getQuadrant());
                    telemetry.addData("Confident?", detection.isConfident());
                    break;
                case TRACKING:
                    LimelightClusterTracker.ClusterPositionResult pos = clusterTracker.getClusterPosition();
                    telemetry.addData("Cluster Valid", pos.isValid());
                    telemetry.addData("Cluster TX (deg)", "%.2f", pos.getTx());
                    telemetry.addData("Cluster Dist (inch)", "%.2f", pos.getDistanceInches());
                    telemetry.addData("Upward Cluster", clusterTracker.getUpwardCluster());
                    break;
                case OFF:
                default:
                    telemetry.addLine("Tracker is OFF. Press A to start detecting, B/Y to track.");
                    break;
            }
        } else {
            telemetry.addLine("ERROR: Limelight hardware not found!");
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        drivetrain.stop();
        if (clusterTracker != null) {
            clusterTracker.setMode(LimelightClusterTracker.Mode.OFF);
        }
    }
}
