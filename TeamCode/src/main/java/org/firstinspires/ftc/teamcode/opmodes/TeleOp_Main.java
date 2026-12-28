package org.firstinspires.ftc.teamcode.opmodes;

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
import org.firstinspires.ftc.teamcode.subsystems.FieldSimulator;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Blackboard;

import java.util.Locale;

@TeleOp(name = "TeleOp Robot Main", group = "Main")
public class TeleOp_Main extends OpMode {

    private static final double STICK_THRESHOLD = 0.15;

    private RobotHardware robot;
    private Drivetrain drivetrain;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;
    private FieldSimulator fieldSimulator;
    private CommandScheduler scheduler;

    private Alliance.Color currentAlliance = Alliance.Color.BLUE;

    private enum DebugMode {
        OFF,
        TURRET_DEBUG,
        FIELD_SIM
    }
    private DebugMode currentDebugMode = DebugMode.OFF;

    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final MovingStatistics loopTimes = new MovingStatistics(100);

    @Override
    public void init() {
        telemetry.addData("Status", "Initializing TeleOp Main...");

        Object consumedObj = blackboard.getOrDefault(Blackboard.AUTO_DATA_CONSUMED_KEY, true);
        boolean isAutoDataConsumed = (consumedObj instanceof Boolean) ? (Boolean) consumedObj : true;
        boolean hasAutoData = blackboard.containsKey(Blackboard.ROBOT_POSE_KEY) && !isAutoDataConsumed;
        Object allianceObj = blackboard.getOrDefault(Blackboard.ALLIANCE_KEY, Alliance.Color.BLUE);
        if (allianceObj instanceof Alliance.Color) {
            currentAlliance = (Alliance.Color) allianceObj;
        }

        robot = new RobotHardware();
        robot.init(hardwareMap);

        drivetrain = new Drivetrain(robot);
        intake = new Intake(robot);
        turret = new Turret(robot);
        shooter = new Shooter(robot);
        fieldSimulator = new FieldSimulator();
        scheduler = new CommandScheduler(drivetrain, intake, shooter, turret);

        scheduler.setTeleOpMode(true);

        turret.startOdoTracking();
        turret.setAllianceToTrack(currentAlliance);
        shooter.setShootPollen(currentAlliance);


        if (hasAutoData) {
            Pose2D initialPose = (Pose2D) blackboard.getOrDefault(
                    Blackboard.ROBOT_POSE_KEY,
                    new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0)
            );
            Object turretAngleObj = blackboard.getOrDefault(Blackboard.TURRET_ANGLE_KEY, 0.0);
            double initialTurretAngle = (turretAngleObj instanceof Number) ? ((Number) turretAngleObj).doubleValue() : 0.0;

            drivetrain.setPosition(initialPose);
            // The new Turret reads 0 wherever it is, so tell it the real angle. It keeps tracking the hive.
            turret.setInitialPosition(initialTurretAngle);

            // Mark auto data as consumed so subsequent TeleOp runs don't reuse stale values
            blackboard.put(Blackboard.AUTO_DATA_CONSUMED_KEY, true);

            System.out.printf(Locale.US, "TELEOP INIT: Using Auto-Saved Data. Pose: (%.1f, %.1f, %.1f), Turret Angle: %.1f°, Alliance: %s%n",
                    initialPose.getX(DistanceUnit.INCH),
                    initialPose.getY(DistanceUnit.INCH),
                    initialPose.getHeading(AngleUnit.DEGREES),
                    initialTurretAngle,
                    currentAlliance.toString());
        } else {
            // TODO: Temporarily set a custom starting position instead of default reset
            Pose2D customPose = new Pose2D(DistanceUnit.INCH, -34.0, -12.0, AngleUnit.DEGREES, 0.0);
            drivetrain.setPosition(customPose);
            // drivetrain.resetOdometry();

            gamepad1.rumble(500);

            System.out.printf(Locale.US, "TELEOP INIT: Custom Start Position. Pose: (%.1f, %.1f, %.1f), Alliance: %s%n",
                    customPose.getX(DistanceUnit.INCH),
                    customPose.getY(DistanceUnit.INCH),
                    customPose.getHeading(AngleUnit.DEGREES),
                    currentAlliance.toString());
            // System.out.printf(Locale.US, "TELEOP INIT: No Auto-Saved Data Found (or already consumed). Using Defaults. Pose: (0.0, 0.0, 0.0), Turret Angle: 0.0°, Alliance: %s%n",
            //         currentAlliance.toString());
        }

        intake.setIntakeState(Intake.IntakePosition.UP);

        telemetry.addData("Status", "Initialization Complete");
        telemetry.addData("Alliance", currentAlliance.toString());
        telemetry.update();
    }

    @Override
    public void init_loop() {
        telemetry.addData("Status", "Ready for Match Start. Review Controls:");
        telemetry.addData("Alliance", currentAlliance.toString());
        telemetry.addLine("---------------------------------------------");
        telemetry.addLine("=== DRIVER (GAMEPAD 1) ===");
        telemetry.addLine("  Left Stick: Drive/Strafe | Right Stick: Turn");
        telemetry.addLine("  Start: Emergency Shutdown All Subsystems");
        telemetry.addLine("  Back: Toggle Debug Mode (OFF -> TURRET_DEBUG -> FIELD_SIM)");
        telemetry.addLine("  A Button: Reset Odometry Pose");
        telemetry.addLine("=== OPERATOR (GAMEPAD 2) ===");
        telemetry.addLine("  Right Trigger: Hold to Shoot");
        telemetry.addLine("  Right Bumper: Toggle Intake State (LOW <-> MID)");
        telemetry.addLine("  Left Bumper: Toggle Intake Wedge (BOTTOM <-> TOP)");
        telemetry.addLine("  D-Pad Left/Right: Hood Preset (0.493 / 0.40)");
        telemetry.addLine("  D-Pad Up/Down: Adjust Hood Position (+/- 0.01)");
        telemetry.addLine("  Right Stick X: Manual Turret Override");
        telemetry.addLine("  Back: Toggle Alliance Color (BLUE <-> RED)");
        telemetry.addLine("  A Button: Toggle Auto Ammo (AUTO_POLLEN <-> AUTO_NECTAR)");
        telemetry.addLine("  Start: Emergency Shutdown All Subsystems");
        telemetry.update();
    }

    @Override
    public void start() {
        matchTimer.reset();
        loopTimer.reset();

        intake.setIntakeState(Intake.IntakePosition.LOW);
        setDebugMode(DebugMode.OFF);
        shooter.update(intake, turret, drivetrain);
        shooter.setShootPollen(currentAlliance);
    }

    @Override
    public void loop() {
        for (LynxModule hub : robot.allHubs) {
            hub.clearBulkCache();
        }

        scheduler.update();

        handleDriverControls();
        handleOperatorControls();

        drivetrain.update();
        intake.update();
        shooter.update(intake, turret, drivetrain);
        turret.update(drivetrain);
        fieldSimulator.update(drivetrain);

        updateTelemetryReport();

        loopTimes.add(loopTimer.nanoseconds());
        loopTimer.reset();
    }

    private void stopAllSubsystems() {
        drivetrain.stop();
        intake.stop();
        shooter.stop();
        turret.stop();
        fieldSimulator.setActive(false);
        scheduler.cancelAll();
    }

    private void handleDriverControls() {
        double driveY = -gamepad1.left_stick_y;
        double driveX = gamepad1.left_stick_x * 1.1;
        double turn = -gamepad1.right_stick_x;

        if (drivetrain.isBusy()) {
            if (Math.abs(driveY) > STICK_THRESHOLD ||
                    Math.abs(driveX) > STICK_THRESHOLD ||
                    Math.abs(turn) > STICK_THRESHOLD) {
                drivetrain.stop();
                scheduler.cancelAll();
                telemetry.addLine("OVERRIDE: Auto Path Cancelled");
            }
        }

        if (!drivetrain.isBusy()) {
            drivetrain.drive(driveY, driveX, turn);
        }

        if (gamepad1.startWasPressed() || gamepad2.startWasPressed()) {
            stopAllSubsystems();
        }

        if (gamepad1.backWasPressed()) {
            int nextOrdinal = (currentDebugMode.ordinal() + 1) % DebugMode.values().length;
            setDebugMode(DebugMode.values()[nextOrdinal]);
        }

        if (gamepad1.aWasPressed()) {
            drivetrain.resetOdometry();
        }
    }

    private void handleOperatorControls() {
        if (gamepad1.startWasPressed() || gamepad2.startWasPressed()) {
            stopAllSubsystems();
        }

        if (gamepad2.backWasPressed()) {
            currentAlliance = (currentAlliance == Alliance.Color.BLUE) ? Alliance.Color.RED : Alliance.Color.BLUE;
            turret.setAllianceToTrack(currentAlliance);
            if (shooter.getControlMode() == Shooter.ControlMode.AUTO_NECTAR) {
                shooter.setShootNectar(currentAlliance);
            } else {
                shooter.setShootPollen(currentAlliance);
            }
        }

        if (gamepad2.aWasPressed()) {
            if (shooter.getControlMode() == Shooter.ControlMode.AUTO_NECTAR) {
                shooter.setShootPollen(currentAlliance);
            } else {
                shooter.setShootNectar(currentAlliance);
            }
        }

        boolean isShooting = (gamepad2.right_trigger > 0.3);
        shooter.shoot(isShooting);

        if (gamepad2.rightBumperWasPressed()) {
            if (intake.getIntakePosition() == Intake.IntakePosition.LOW) {
                intake.setIntakeState(Intake.IntakePosition.MID);
            } else {
                intake.setIntakeState(Intake.IntakePosition.LOW);
            }
        }

        if (gamepad2.leftBumperWasPressed()) {
            if (intake.getLiftState() == Intake.LiftState.BOTTOM) {
                intake.setWedgeState(Intake.LiftState.TOP);
            } else {
                intake.setWedgeState(Intake.LiftState.BOTTOM);
            }
        }

        if (gamepad2.dpadLeftWasPressed()) {
            shooter.setHoodPosition(0.493);
        }
        if (gamepad2.dpadRightWasPressed()) {
            shooter.setHoodPosition(0.40);
        }
        if (gamepad2.dpadUpWasPressed()) {
            shooter.incrementHoodPosition(0.001);
        }
        if (gamepad2.dpadDownWasPressed()) {
            shooter.incrementHoodPosition(-0.001);
        }

        if (gamepad2.yWasPressed()) {
            shooter.incrementTargetRPM(100.0);
        }
        if (gamepad2.xWasPressed()) {
            shooter.incrementTargetRPM(-100.0);
        }

        double manualStick = -gamepad2.right_stick_x;
        if (Math.abs(manualStick) > 0.05) {
            turret.setControlMode(Turret.ControlMode.MANUAL);
            turret.setManualPower(manualStick);
        }
    }

    private void setDebugMode(DebugMode mode) {
        currentDebugMode = mode;
        turret.setDebug(false);
        fieldSimulator.setActive(false);

        switch (mode) {
            case OFF:
                break;
            case TURRET_DEBUG:
                turret.setDebug(true);
                break;
            case FIELD_SIM:
                fieldSimulator.setActive(true);
                break;
        }
    }

    private void updateTelemetryReport() {
        telemetry.addData("Match Time", "%.1f s", matchTimer.seconds());
        telemetry.addData("Loop Freq (Hz)", "%.1f", 1 / (loopTimes.getMean() / 1e9));
        telemetry.addData("Alliance Color", currentAlliance.toString());
        telemetry.addData("Debug Mode", currentDebugMode.toString());

        Pose2D pose = drivetrain.getPose();
        telemetry.addData("Robot Pose", "X: %.1f in | Y: %.1f in | H: %.1f°",
                pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH), pose.getHeading(AngleUnit.DEGREES));

        double distToHive = drivetrain.getDistanceFromHive(currentAlliance);
        double angleToHive = drivetrain.getAngleToHive(currentAlliance);
        telemetry.addData("Hive Targeting", "Dist: %.1f in | Angle: %.1f°", distToHive, angleToHive);

        telemetry.addData("Intake Preset", intake.getIntakePosition());
        telemetry.addData("Lift State", intake.getLiftState());
        telemetry.addData("Lift Position", "%d", intake.getWedgeController().getLiftPosition());

        telemetry.addData("Turret Mode", turret.getControlMode());
        telemetry.addData("Turret Pos", "%.1f deg", turret.getTurretPosition());
        telemetry.addData("Shooter Auto Mode", shooter.getControlMode());
        telemetry.addData("Shooter RPM", "%.0f", shooter.getShooter1TargetRPM());

        telemetry.addData("Hood Position", "%.3f", shooter.getTargetHoodPosition());

        telemetry.update();
    }

    @Override
    public void stop() {
        stopAllSubsystems();
    }
}
