package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.commands.CommandBase;
import org.firstinspires.ftc.teamcode.commands.CommandScheduler;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FieldArea;
import org.firstinspires.ftc.teamcode.opmodes.AutoSequenceFactory;

import java.util.Locale;

/**
 * Master Autonomous Manager.
 * Detects Alliance, Position, and Pattern automatically.
 * Press 'A' to toggle Manual Override for Alliance and Position.
 */
@Autonomous(name = "Master Auto Manager", group = "Main")
public class Master_Auto_Main extends OpMode {

    // --- Subsystems ---
    private RobotHardware robot;
    private Drivetrain drivetrain;
    private Intake intake;
    private Turret turret;
    private CommandScheduler scheduler;

    // --- Selection State ---
    private boolean isManualOverride = false;
    private int manualConfigIndex = 0; // 0 to 19 (Pos x Alliance x Variant)
    private int selectedVariantIndex = 0; // Used for Auto-Mode only
    private final String[] variantLabels = {"A", "B", "C", "D", "E"};
    private static final String[] FAR_TITLES = {"Corner Husky", "Corner & Spike", "BIOBUZZ Test Auto", "BioBuzz Test Auto V2", "Husky Test"};
    private static final String[] NEAR_TITLES = {"Double Gate", "Open Gate", "Sort", "TBD", "TBD"};

    private double startDelay = 0.0;

    @Override
    public void init() {
        telemetry.addData("Status", "Initializing Master Manager...");

        robot = new RobotHardware();
        robot.init(hardwareMap);

        drivetrain = new Drivetrain(robot);
        intake = new Intake(robot);
        turret = new Turret(robot);

        drivetrain.resetOdometry();
        scheduler = new CommandScheduler(drivetrain, intake, 29.0);

        turret.startLimelightDetecting();

        startDelay = 0.0;
        isManualOverride = false;
        manualConfigIndex = 0;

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
            if (isManualOverride) manualConfigIndex = 0; // Start at index 0 as requested
        }

        if (isManualOverride) {
            // Handle scrolling through all 20 options
            if (gamepad1.dpadDownWasPressed()) manualConfigIndex = (manualConfigIndex + 1) % 20;
            if (gamepad1.dpadUpWasPressed()) manualConfigIndex = (manualConfigIndex + 19) % 20;
        } else {
            // Handle Variant Selection (Auto Mode Only)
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
        FieldArea fieldArea;
        int variant;

        intake.stop();

        if (isManualOverride) {
            int posIdx = manualConfigIndex / 10; // 0 = NEAR (Front), 1 = FAR (Back)
            fieldArea = (posIdx == 0) ? FieldArea.FRONT : FieldArea.BACK;
            alliance = ((manualConfigIndex / 5) % 2 == 0) ? Alliance.Color.BLUE : Alliance.Color.RED;
            variant = manualConfigIndex % 5;
        } else {
            Alliance.Color detected = turret.getLimelightDetectionResult().getAlliance();
            alliance = (detected != Alliance.Color.UNKNOWN) ? detected : Alliance.Color.BLUE;
            fieldArea = drivetrain.getFieldArea(); // Based on detected front or back of field
            variant = selectedVariantIndex;
        }

        buildAutonomousSequence(alliance, fieldArea, variant, startDelay);
    }

    @Override
    public void loop() {
        for (LynxModule module : robot.allHubs) {
            module.clearBulkCache();
        }
        drivetrain.update();
        intake.update();
        turret.update(drivetrain);
        scheduler.update();
        updateTelemetry();
    }

    @Override
    public void stop() {
        CommandBase.saveAutoState(drivetrain, turret);
        if (scheduler != null) scheduler.reset();
        super.stop();
    }

    private void displayUI() {
        if (isManualOverride) {
            telemetry.addLine("=== MANUAL OVERRIDE ACTIVE ===");
            telemetry.addLine("DPAD Up/Down: Select Config | 'A': Back to Auto");
            telemetry.addLine("------------------------------------------");

            // Show a scrolling window of the 20 options
            int start = Math.max(0, manualConfigIndex - 2);
            int end = Math.min(19, start + 5);
            for (int i = start; i <= end; i++) {
                String label = getOptionLabel(i);
                if (i == manualConfigIndex) {
                    telemetry.addLine(" > " + label + " <");
                } else {
                    telemetry.addLine("   " + label);
                }
            }
        } else {
            telemetry.addLine("=== AUTO DETECTION MODE ===");
            telemetry.addLine("'A': Toggle Manual Override");

            Alliance.Color detectedAll = turret.getLimelightDetectionResult().getAlliance();
            FieldArea detectedArea = drivetrain.getFieldArea();
            String areaName = (detectedArea == FieldArea.FRONT) ? "FRONT (NEAR)" : "BACK (FAR)";
            String title = (detectedArea == FieldArea.FRONT) ? NEAR_TITLES[selectedVariantIndex] : FAR_TITLES[selectedVariantIndex];

            telemetry.addData("Alliance", detectedAll == Alliance.Color.UNKNOWN ? "DETECTING..." : detectedAll);
            telemetry.addData("Field Area", areaName);
            telemetry.addData("Selected Variant", "%s (%s)", variantLabels[selectedVariantIndex], title);
            telemetry.addData("Start Delay", "%.1fs", startDelay);
        }
        telemetry.update();
    }

    private String getOptionLabel(int index) {
        int posIdx = index / 10;
        int allianceIdx = (index / 5) % 2;
        int variantIdx = index % 5;
        String pos = (posIdx == 0) ? "NEAR" : "FAR";
        String alliance = (allianceIdx == 0) ? "BLUE" : "RED";
        String variant = variantLabels[variantIdx];
        String title = (posIdx == 0) ? NEAR_TITLES[variantIdx] : FAR_TITLES[variantIdx];
        return String.format(Locale.US, "%s %s - %s (%s)", pos, alliance, variant, title);
    }

    private void buildAutonomousSequence(Alliance.Color alliance, FieldArea fieldArea, int variantIndex, double delay) {
        AutoSequenceFactory factory = new AutoSequenceFactory(scheduler, drivetrain, intake, alliance, delay);
        switch (variantIndex) {
            case 0:
                factory.buildAleTest();
                break;
            case 1:
                factory.bioBuzzPracticeAuto();
                break;
            case 2:
                factory.buildFarCornerV2();
                break;
            default:
                factory.buildAleTest();
                break;
        }
    }

    private void updateTelemetry() {
        telemetry.addData("Status", "Running Auto...");
        telemetry.addData("Turret Pos", "%.1f deg", turret.getTurretPosition());
        telemetry.update();
    }
}
