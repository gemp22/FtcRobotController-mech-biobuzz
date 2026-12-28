package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.commands.CommandBase;
import org.firstinspires.ftc.teamcode.commands.CommandScheduler;
import org.firstinspires.ftc.teamcode.commands.StopShooterCommand;
import org.firstinspires.ftc.teamcode.commands.WaitCommand;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;

import java.util.Locale;

/**
 * Master Autonomous Manager.
 * Detects Alliance, Field Location Category (GARDEN vs LOADING_ZONE), and Variant automatically using Limelight.
 * Press 'A' to toggle Manual Override across all 20 configurations (Alliance x Category x Variant).
 */
@Autonomous(name = "Master Auto Manager", group = "Main")
public class Master_Auto_Main extends OpMode {

    // --- Subsystems ---
    private RobotHardware robot;
    private Drivetrain drivetrain;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;
    private CommandScheduler scheduler;

    // --- Field Location Categories ---
    public enum FieldLocationCategory {
        GARDEN,
        LOADING_ZONE
    }

    private static final String[] GARDEN_TITLES = {
            "Sample: shoot 4, collect 4 from garden, shoot at front hive, park",
            "Sample: same as A, but collects from garden with the camera (AutoIntake)",
            "Garden Variant C",
            "Garden Variant D",
            "Garden Variant E"
    };

    private static final String[] LOADING_ZONE_TITLES = {
            "Wait 5s, shoot 4 pollens, then park",
            "Wait 5s, shoot 4 pollens, grab random pollens from field, shoot, then park",
            "Loading Zone Variant C",
            "Loading Zone Variant D",
            "Loading Zone Variant E"
    };

    // --- Selection State ---
    private boolean isManualOverride = false;
    private int manualConfigIndex = 0; // 0 to 19 for (2 alliances x 2 categories x 5 variants)
    private int selectedVariantIndex = 0; // 0 to 4 within the detected category for Auto Mode
    private final String[] variantLabels = {"A", "B", "C", "D", "E"};
    private double startDelay = 0.0;
    private Alliance.Color selectedAlliance = Alliance.Color.UNKNOWN; // Set when auto starts

    @Override
    public void init() {
        telemetry.addData("Status", "Initializing Master Manager...");

        robot = new RobotHardware();
        robot.init(hardwareMap);

        drivetrain = new Drivetrain(robot);
        intake = new Intake(robot);
        shooter = new Shooter(robot);
        turret = new Turret(robot);

        drivetrain.resetOdometry();
        scheduler = new CommandScheduler(drivetrain, intake, shooter, turret, 29.0);

        turret.startLimelightDetecting();

        startDelay = 0.0;
        isManualOverride = false;
        manualConfigIndex = 0;
        selectedVariantIndex = 0;

        telemetry.update();
    }

    @Override
    public void init_loop() {
        for (LynxModule module : robot.allHubs) {
            module.clearBulkCache();
        }

        turret.update(drivetrain);

        // Toggle Manual Override
        if (gamepad1.aWasPressed()) {
            isManualOverride = !isManualOverride;
            if (isManualOverride) manualConfigIndex = 0;
        }

        if (isManualOverride) {
            // Handle scrolling through all 20 options (2 alliances x 2 categories x 5 variants)
            if (gamepad1.dpadDownWasPressed()) manualConfigIndex = (manualConfigIndex + 1) % 20;
            if (gamepad1.dpadUpWasPressed()) manualConfigIndex = (manualConfigIndex + 19) % 20;
        } else {
            // Handle Variant Selection within detected category (0 to 4)
            if (gamepad1.dpadDownWasPressed()) selectedVariantIndex = (selectedVariantIndex + 1) % 5;
            if (gamepad1.dpadUpWasPressed()) selectedVariantIndex = (selectedVariantIndex + 4) % 5;
        }

        // Handle Start Delay (Horizontal DPAD)
        if (gamepad1.dpadRightWasPressed()) startDelay += 2.0;
        if (gamepad1.dpadLeftWasPressed()) startDelay = Math.max(0, startDelay - 2.0);

        displayUI();
    }

    @Override
    public void start() {
        Alliance.Color alliance;
        FieldLocationCategory category;
        int variant;

        intake.stop();

        if (isManualOverride) {
            int allianceIdx = manualConfigIndex / 10; // 0 = BLUE, 1 = RED
            int categoryIdx = (manualConfigIndex / 5) % 2; // 0 = GARDEN, 1 = LOADING_ZONE
            variant = manualConfigIndex % 5; // 0 to 4

            alliance = (allianceIdx == 0) ? Alliance.Color.BLUE : Alliance.Color.RED;
            category = (categoryIdx == 0) ? FieldLocationCategory.GARDEN : FieldLocationCategory.LOADING_ZONE;

            System.out.printf(Locale.US, "[%.3fs] MASTER AUTO START: Manual Override Active. Alliance=%s, Category=%s, Variant=%d, Delay=%.1fs%n",
                    CommandScheduler.getElapsedTime(),
                    alliance,
                    category,
                    variant,
                    startDelay);
        } else {
            Alliance.Quadrant quadrant = turret.getLimelightDetectionResult().getQuadrant();
            DetectedFieldState state = resolveQuadrantState(quadrant);
            alliance = state.alliance;
            category = state.category;
            variant = selectedVariantIndex;

            boolean isDetected = (quadrant != Alliance.Quadrant.UNKNOWN);
            System.out.printf(Locale.US, "[%.3fs] MASTER AUTO START: Auto Detection Mode. Quadrant=%s, Detected=%b, Resolved Alliance=%s, Category=%s, Variant=%d, Delay=%.1fs%n",
                    CommandScheduler.getElapsedTime(),
                    quadrant,
                    isDetected,
                    alliance,
                    category,
                    variant,
                    startDelay);
        }

        selectedAlliance = alliance;
        turret.setAllianceToTrack(alliance);
        shooter.setAlliance(alliance);

        buildAutonomousSequence(alliance, category, variant, startDelay);
    }

    @Override
    public void loop() {
        for (LynxModule module : robot.allHubs) {
            module.clearBulkCache();
        }
        drivetrain.update();
        intake.update();
        shooter.update(intake, turret, drivetrain);
        turret.update(drivetrain);
        scheduler.update();
        updateTelemetry();
    }

    @Override
    public void stop() {
        CommandBase.saveAutoState(drivetrain, turret, selectedAlliance);
        if (scheduler != null) scheduler.reset();
        super.stop();
    }

    private static class DetectedFieldState {
        final Alliance.Color alliance;
        final FieldLocationCategory category;

        DetectedFieldState(Alliance.Color alliance, FieldLocationCategory category) {
            this.alliance = alliance;
            this.category = category;
        }
    }

    private DetectedFieldState resolveQuadrantState(Alliance.Quadrant quadrant) {
        switch (quadrant) {
            case FRONT_RED:
                return new DetectedFieldState(Alliance.Color.RED, FieldLocationCategory.GARDEN);
            case BACK_RED:
                return new DetectedFieldState(Alliance.Color.RED, FieldLocationCategory.LOADING_ZONE);
            case FRONT_BLUE:
                return new DetectedFieldState(Alliance.Color.BLUE, FieldLocationCategory.LOADING_ZONE);
            case BACK_BLUE:
                return new DetectedFieldState(Alliance.Color.BLUE, FieldLocationCategory.GARDEN);
            case UNKNOWN:
            default:
                return new DetectedFieldState(Alliance.Color.BLUE, FieldLocationCategory.GARDEN);
        }
    }

    private String getManualOptionLabel(int index) {
        int allianceIdx = index / 10;
        int categoryIdx = (index / 5) % 2;
        int variantIdx = index % 5;
        String allianceStr = (allianceIdx == 0) ? "BLUE" : "RED";
        String categoryStr = (categoryIdx == 0) ? "GARDEN" : "LOADING ZONE";
        String variantLabel = variantLabels[variantIdx];
        String[] titles = (categoryIdx == 0) ? GARDEN_TITLES : LOADING_ZONE_TITLES;
        return String.format(Locale.US, "%s %s - [%s] %s", allianceStr, categoryStr, variantLabel, titles[variantIdx]);
    }

    private void displayUI() {
        if (isManualOverride) {
            telemetry.addData("=== MASTER AUTO MANAGER ===", "MANUAL OVERRIDE");
            telemetry.addLine("'A': Switch to Auto Detection Mode");
            telemetry.addLine("------------------------------------------");
            telemetry.addLine("Select Configuration (D-Pad Up/Down):");

            int start = Math.max(0, manualConfigIndex - 3);
            int end = Math.min(19, start + 6);
            for (int i = start; i <= end; i++) {
                String label = getManualOptionLabel(i);
                if (i == manualConfigIndex) {
                    telemetry.addLine(" > " + label + " <");
                } else {
                    telemetry.addLine("   " + label);
                }
            }
        } else {
            Alliance.Quadrant quadrant = turret.getLimelightDetectionResult().getQuadrant();
            DetectedFieldState state = resolveQuadrantState(quadrant);

            telemetry.addData("=== MASTER AUTO MANAGER ===", "AUTO DETECTION");
            telemetry.addLine("'A': Toggle Manual Override");
            telemetry.addData("Detected Quadrant", quadrant);
            telemetry.addData("Resolved Alliance", state.alliance);
            telemetry.addData("Field Category", state.category);
            telemetry.addLine("------------------------------------------");
            telemetry.addLine("Select Variant (D-Pad Up/Down):");

            String[] activeTitles = (state.category == FieldLocationCategory.GARDEN) ? GARDEN_TITLES : LOADING_ZONE_TITLES;
            for (int i = 0; i < 5; i++) {
                String prefix = (i == selectedVariantIndex) ? " > [" + variantLabels[i] + "] " : "   [ " + variantLabels[i] + " ] ";
                telemetry.addLine(prefix + activeTitles[i]);
            }
        }

        telemetry.addLine("------------------------------------------");
        telemetry.addData("Start Delay (D-Pad L/R)", "%.1fs", startDelay);

        telemetry.update();
    }

    private void buildAutonomousSequence(Alliance.Color alliance, FieldLocationCategory category, int variantIndex, double delay) {
        // Runs when the route finishes or the deadline hits
        scheduler.addTeardown(new StopShooterCommand());

        // Added here so the delay applies to every route
        if (delay > 0) {
            scheduler.add(new WaitCommand(delay).withName("Start Delay"));
        }

        AutoSequenceFactory factory = new AutoSequenceFactory(scheduler, drivetrain, intake, alliance);

        if (category == FieldLocationCategory.GARDEN) {
            switch (variantIndex) {
                case 0:
                    factory.buildGardenSample();
                    break;
                case 1:
                    factory.buildGardenAutoIntakeSample();
                    break;
                case 2:
                    factory.bioBuzzPracticeAuto();
                    break;
                case 3:
                    factory.buildAleTest();
                    break;
                case 4:
                    factory.buildFarCornerV2();
                    break;
                default:
                    factory.buildAleTest();
                    break;
            }
        } else { // LOADING_ZONE
            switch (variantIndex) {
                case 0:
                    factory.bioBuzzPracticeAuto();
                    break;
                case 1:
                    factory.buildFarCornerV2();
                    break;
                case 2:
                    factory.buildAleTest();
                    break;
                case 3:
                    factory.bioBuzzPracticeAuto();
                    break;
                case 4:
                    factory.buildFarCornerV2();
                    break;
                default:
                    factory.bioBuzzPracticeAuto();
                    break;
            }
        }
    }

    private void updateTelemetry() {
        telemetry.addData("Status", "Running Auto...");
        telemetry.addData("Turret Pos", "%.1f deg", turret.getTurretPosition());
        telemetry.update();
    }
}
