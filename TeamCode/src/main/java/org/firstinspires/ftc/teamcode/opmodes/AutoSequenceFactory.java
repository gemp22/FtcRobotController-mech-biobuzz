package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.commands.*;
import org.firstinspires.ftc.teamcode.pathing.CurvePoint;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.util.Alliance;

import java.util.ArrayList;

/**
 * Factory class to build autonomous sequences for any alliance and position.
 * Handles mirroring coordinates and angles automatically.
 */
public class AutoSequenceFactory {

    private final CommandScheduler scheduler;
    private final Drivetrain drivetrain;
    private final Intake intake;
//    private final Shooter shooter;
//    private final Turret turret;
    private final Alliance.Color alliance;
    private final boolean isRed;

    public AutoSequenceFactory(CommandScheduler scheduler, Drivetrain drivetrain, Intake intake, Alliance.Color alliance) {
        this.scheduler = scheduler;
        this.drivetrain = drivetrain;
        this.intake = intake;
//        this.shooter = shooter;
//        this.turret = turret;
        this.alliance = alliance;
        this.isRed = (alliance == Alliance.Color.RED);
    }

    /**
     * Helper to mirror X coordinates based on alliance.
     * Write routes with blue's real field coordinates; red is the same route rotated 180 degrees.
     * +X is up in the simulator's field view (toward the blue garden).
     */
    private double x(double val) {
        return isRed ? -val : val;
    }

    /**
     * Helper to mirror Y coordinates based on alliance.
     * Write routes with blue's real field coordinates; red is the same route rotated 180 degrees.
     * +Y is left in the simulator's field view, so blue's hive, garden and loading zone are at negative Y.
     */
    private double y(double val) {
        return isRed ? -val : val;
    }

    /**
     * Field heading for the RED alliance.
     * The BIOBUZZ field is rotated 180 degrees between alliances (both X and Y are negated),
     * so an absolute field heading turns by 180 degrees.
     * Use for: absolute field headings (SetInitialPoseCommand, AutoIntakeCommand).
     */
    private double h(double blueHeading) {
        if (!isRed) return blueHeading;
        return AngleUnit.normalizeDegrees(blueHeading + 180.0);
    }

    /**
     * Follow angle in radians, identical for both alliances.
     * Follow angles are relative to the direction of travel (90 = front faces along the path),
     * not to the field. Rotating the path already rotates the robot, and left/right don't swap.
     * Use for: All FollowPathCommand follow angles.
     */
    private double fa(double degrees) {
        return Math.toRadians(degrees);
    }

    /**
     * GARDEN A (sample route, copy it to build your own).
     * Shoots the 4 preloaded pollen at the back hive, collects 4 from the garden,
     * shoots them at the front hive, then parks.
     * All values are BLUE field coordinates; x(), y() and h() convert them for red.
     * Setup: robot front facing the garden, turret 90 degrees to the robot's right, facing the hive.
     */
    public void buildGardenSample() {
        boolean debug = true;

        // 1. Tell the robot where it was placed
        scheduler.add(new SetInitialPoseCommand(x(61.50), y(-13.50), h(270.00)).withName("Start Pose"));
        scheduler.add(new SetInitialTurretAngleCommand(90.00));

        // 2. Lower the intake and run it like TeleOp does (feeder: 0.33 = about 2000 RPM)
        scheduler.add(new SetIntakePositionCommand(Intake.IntakePosition.LOW));
        scheduler.add(new IntakeCommand(1.0, 0.33));

        // 3. Shoot the preload at the back hive. The turret and RPM keep following the hive from here on.
        scheduler.add(new PrepareShotCommand(PrepareShotCommand.Ammo.POLLEN));
        scheduler.add(new WaitForShotReadyCommand(3.0));
        scheduler.add(new ShootCommand().withName("Shoot Preload"));

        // 4. Drive forward into the garden, slowing down to collect.
        // The 4s timeout lets the route continue if the robot is stopped by the wall.
        ArrayList<CurvePoint> toGarden = new ArrayList<>();
        toGarden.add(new CurvePoint(x(61.50), y(-13.50), 1.00, 1.00, 10.00, Math.toRadians(60.0), 0.60));
        toGarden.add(new CurvePoint(x(61.50), y(-40.00), 0.80, 0.80, 10.00, Math.toRadians(60.0), 0.60));
        toGarden.add(new CurvePoint(x(61.50), y(-55.00), 0.40, 0.80, 8.00, Math.toRadians(60.0), 0.60));
        scheduler.add(new FollowPathCommand(toGarden, fa(90.00), debug, 4)
                .withName("Drive to Garden"));
        scheduler.add(new WaitCommand(0.5).withName("Collect Pollen"));

        // 5. Drive backwards around the hives, ending with heading 0
        ArrayList<CurvePoint> aroundHives = new ArrayList<>();
        aroundHives.add(new CurvePoint(x(61.50), y(-55.00), 0.60, 0.80, 8.00, Math.toRadians(60.0), 0.60));
        aroundHives.add(new CurvePoint(x(60.00), y(-46.00), 0.80, 0.80, 10.00, Math.toRadians(60.0), 0.60));
        aroundHives.add(new CurvePoint(x(46.00), y(-42.00), 1.00, 0.80, 10.00, Math.toRadians(60.0), 0.60));
        aroundHives.add(new CurvePoint(x(-40.00), y(-42.00), 1.00, 0.80, 10.00, Math.toRadians(60.0), 0.60));
        aroundHives.add(new CurvePoint(x(-52.00), y(-42.00), 0.60, 0.80, 8.00, Math.toRadians(60.0), 0.60));
        scheduler.add(new FollowPathCommand(aroundHives, fa(-90.00), debug)
                .withName("Drive Around Hives"));

        // 6. Strafe left to the shooting spot, keeping heading 0
        ArrayList<CurvePoint> toFrontHive = new ArrayList<>();
        toFrontHive.add(new CurvePoint(x(-52.00), y(-42.00), 0.80, 0.80, 10.00, Math.toRadians(60.0), 0.60));
        toFrontHive.add(new CurvePoint(x(-52.00), y(-14.00), 0.60, 0.80, 8.00, Math.toRadians(60.0), 0.60));
        scheduler.add(new FollowPathCommand(toFrontHive, fa(0.00), debug)
                .withName("Strafe to Front Hive"));

        // 7. Shoot at the front hive
        scheduler.add(new WaitForShotReadyCommand(2.0));
        scheduler.add(new ShootCommand().withName("Shoot Garden Pollen"));

        // 8. Stop the shooter and intake, then strafe right to park
        scheduler.add(new StopShooterCommand());
        scheduler.add(new IntakeCommand(0.0).withName("Intake OFF"));
        scheduler.add(new SetIntakePositionCommand(Intake.IntakePosition.UP));
        ArrayList<CurvePoint> toPark = new ArrayList<>();
        toPark.add(new CurvePoint(x(-52.00), y(-14.00), 1.00, 0.80, 10.00, Math.toRadians(60.0), 0.60));
        toPark.add(new CurvePoint(x(-46.00), y(-57.50), 0.60, 0.80, 8.00, Math.toRadians(60.0), 0.60));
        scheduler.add(new FollowPathCommand(toPark, fa(180.00), debug)
                .withName("Park"));
    }

    /**
     * GARDEN B (sample route with camera pickup, copy it to build your own).
     * Same as GARDEN A, but uses the intake camera to find and collect the garden pollen.
     * Shoots the 4 preloaded pollen at the back hive, collects from the garden,
     * shoots them at the front hive, then parks.
     * All values are BLUE field coordinates; x(), y() and h() convert them for red.
     * Setup: robot front facing the garden, turret 90 degrees to the robot's right, facing the hive.
     */
    public void buildGardenAutoIntakeSample() {
        boolean debug = true;

        // 1. Tell the robot where it was placed
        scheduler.add(new SetInitialPoseCommand(x(61.50), y(-13.50), h(270.00)).withName("Start Pose"));
        scheduler.add(new SetInitialTurretAngleCommand(90.00));

        // 2. Lower the intake and run it like TeleOp does (feeder: 0.33 = about 2000 RPM)
        scheduler.add(new SetIntakePositionCommand(Intake.IntakePosition.LOW));
        scheduler.add(new IntakeCommand(1.0, 0.33));

        // 3. Shoot the preload at the back hive. The turret and RPM keep following the hive from here on.
        scheduler.add(new PrepareShotCommand(PrepareShotCommand.Ammo.POLLEN));
        scheduler.add(new WaitForShotReadyCommand(3.0));
        scheduler.add(new ShootCommand().withName("Shoot Preload"));

        // 4. Drive closer to the garden, then let the camera find the pollen and drive into it.
        // Ends away from the side wall (x=54), so the robot has room to turn while it looks for pollen.
        // AutoIntake: heading, scan if nothing is seen, search timeout, blind finish inches, max inches
        ArrayList<CurvePoint> toGarden = new ArrayList<>();
        toGarden.add(new CurvePoint(x(61.50), y(-13.50), 1.00, 1.00, 10.00, Math.toRadians(60.0), 0.60));
        toGarden.add(new CurvePoint(x(54.00), y(-32.00), 0.60, 0.80, 8.00, Math.toRadians(60.0), 0.60));
        scheduler.add(new FollowPathCommand(toGarden, fa(90.00), debug, 4)
                .withName("Drive Near Garden"));
        scheduler.add(new AutoIntakeCommand(h(270.00), true, 3.0, 8.0, 40.0)
                .withName("Collect Pollen"));

        // 5. Drive backwards around the hives, ending with heading 0.
        // AutoIntake can end anywhere near the garden; the robot joins this path at the closest point.
        ArrayList<CurvePoint> aroundHives = new ArrayList<>();
        aroundHives.add(new CurvePoint(x(61.50), y(-55.00), 0.60, 0.80, 8.00, Math.toRadians(60.0), 0.60));
        aroundHives.add(new CurvePoint(x(60.00), y(-46.00), 0.80, 0.80, 10.00, Math.toRadians(60.0), 0.60));
        aroundHives.add(new CurvePoint(x(46.00), y(-42.00), 1.00, 0.80, 10.00, Math.toRadians(60.0), 0.60));
        aroundHives.add(new CurvePoint(x(-40.00), y(-42.00), 1.00, 0.80, 10.00, Math.toRadians(60.0), 0.60));
        aroundHives.add(new CurvePoint(x(-52.00), y(-42.00), 0.60, 0.80, 8.00, Math.toRadians(60.0), 0.60));
        scheduler.add(new FollowPathCommand(aroundHives, fa(-90.00), debug)
                .withName("Drive Around Hives"));

        // 6. Strafe left to the shooting spot, keeping heading 0
        ArrayList<CurvePoint> toFrontHive = new ArrayList<>();
        toFrontHive.add(new CurvePoint(x(-52.00), y(-42.00), 0.80, 0.80, 10.00, Math.toRadians(60.0), 0.60));
        toFrontHive.add(new CurvePoint(x(-52.00), y(-14.00), 0.60, 0.80, 8.00, Math.toRadians(60.0), 0.60));
        scheduler.add(new FollowPathCommand(toFrontHive, fa(0.00), debug)
                .withName("Strafe to Front Hive"));

        // 7. Shoot at the front hive
        scheduler.add(new WaitForShotReadyCommand(2.0));
        scheduler.add(new ShootCommand().withName("Shoot Garden Pollen"));

        // 8. Stop the shooter and intake, then strafe right to park
        scheduler.add(new StopShooterCommand());
        scheduler.add(new IntakeCommand(0.0).withName("Intake OFF"));
        scheduler.add(new SetIntakePositionCommand(Intake.IntakePosition.UP));
        ArrayList<CurvePoint> toPark = new ArrayList<>();
        toPark.add(new CurvePoint(x(-52.00), y(-14.00), 1.00, 0.80, 10.00, Math.toRadians(60.0), 0.60));
        toPark.add(new CurvePoint(x(-46.00), y(-57.50), 0.60, 0.80, 8.00, Math.toRadians(60.0), 0.60));
        scheduler.add(new FollowPathCommand(toPark, fa(180.00), debug)
                .withName("Park"));
    }

    /**
     * FAR Variant B: Corner & Spike
     */
    public void buildFarCornerV2() {
//        commonFarInit();
        boolean debug = true;
        scheduler.add(new SetInitialPoseCommand(x(-62.04), y(14.00), h(0.00)));


        // 1. Preload
//        scheduler.add(new SetShooterPreloadModeCommand().withName("set to preload"));

        // 2. Drive to Shooting Spot
        ArrayList<CurvePoint> pathToShoot = new ArrayList<>();
        pathToShoot.add(new CurvePoint(x(-62.04), y(14.00), 1.00, 1.00, 5, Math.toRadians(60.0), 1.00));
        pathToShoot.add(new CurvePoint(x(-54.90), y(11.88), 1.00, 1.00, 5, Math.toRadians(60.0), 1.00));
        pathToShoot.add(new CurvePoint(x(-49.00), y(11.88), 0.80, 1.00, 5, Math.toRadians(60.0), 1.00));
        scheduler.add(new FollowPathCommand(pathToShoot, fa(90), debug)
                .withName("Drive to Shooting Spot"));

        scheduler.add(new WaitCommand(1.5));

        scheduler.add(new IntakeCommand(1.0));

        // 3. Drive to Corner
        ArrayList<CurvePoint> driveToCornerA = new ArrayList<>();
        driveToCornerA.add(new CurvePoint(x(-50.70), y(11.70), 1.00, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        driveToCornerA.add(new CurvePoint(x(-50.70), y(44.22), 1.00, 0.40, 5.00, Math.toRadians(60.0), 0.60));
        driveToCornerA.add(new CurvePoint(x(-50.70), y(55.50), 1.00, 0.40, 5.00, Math.toRadians(60.0), 0.60));
        scheduler.add(new FollowPathCommand(driveToCornerA, fa(115), debug, 4)
                .withName("Drive to Corner A"));

        scheduler.add(new WaitCommand(.3));

        scheduler.add(new IntakeCommand(-1.0));

        scheduler.add(new WaitCommand(3));
        scheduler.add(new IntakeCommand(0.0).withName("Intake OFF"));

        ArrayList<CurvePoint> driveToCornerB = new ArrayList<>();
        driveToCornerB.add(new CurvePoint(x(-50.58), y(63.02), 1.00, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        driveToCornerB.add(new CurvePoint(x(-55.26), y(47.76), 1.00, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        scheduler.add(new FollowPathCommand(driveToCornerB, fa(-90), debug, 2)
                .withName("Drive to Corner B"));

        ArrayList<CurvePoint> driveToCornerC = new ArrayList<>();
        driveToCornerC.add(new CurvePoint(x(-55.26), y(47.76), 1.00, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        driveToCornerC.add(new CurvePoint(x(-61.02), y(59.76), 1.00, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        scheduler.add(new FollowPathCommand(driveToCornerC, fa(90), debug, 2)
                .withName("Drive to Corner C"));

        scheduler.add(new WaitCommand(0.3));

        // 4. Drive to Shoot Spot 2
        ArrayList<CurvePoint> driveToShoot2 = new ArrayList<>();
        driveToShoot2.add(new CurvePoint(x(-61.20), y(58.86), 0.40, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        driveToShoot2.add(new CurvePoint(x(-53.64), y(15.48), 1.00, 1.00, 10.00, Math.toRadians(60.0), 1.00));
        scheduler.add(new FollowPathCommand(driveToShoot2, fa(180), debug)
                .withName("Drive to Shoot spot 2"));

        // 5. Drive to Spike 1
        ArrayList<CurvePoint> pathToSpike1 = new ArrayList<>();
        pathToSpike1.add(new CurvePoint(x(-49.14), y(11.88), 1.00, 1.00, 10.00, Math.toRadians(60.0), 1.00));
        pathToSpike1.add(new CurvePoint(x(-36.00), y(22.14), 1.00, 1.00, 10.00, Math.toRadians(60.0), 1.00));
        pathToSpike1.add(new CurvePoint(x(-35.46), y(42.66), 0.80, 0.80, 10.00, Math.toRadians(60.0), 0.60));
        pathToSpike1.add(new CurvePoint(x(-35.28), y(51.82), 0.40, 0.80, 10.00, Math.toRadians(60.0), 0.60));
        scheduler.add(new FollowPathCommand(pathToSpike1, fa(90), debug).withName("Drive to Spike 1"));

        // 6. Drive to Shoot Spot 3
        ArrayList<CurvePoint> pathToShot3 = new ArrayList<>();
        pathToShot3.add(new CurvePoint(x(-35.28), y(51.84), 1.00, 1.00, 5.00, Math.toRadians(60.0), 1.00));
        pathToShot3.add(new CurvePoint(x(-46.62), y(12.62), 1.00, 1.00, 5.00, Math.toRadians(60.0), 1.00));
        scheduler.add(new FollowPathCommand(pathToShot3, fa(-90), debug)
                .withName("Drive to Shoot Spot 3"));

        ArrayList<CurvePoint> driveToCornerH = new ArrayList<>();
        driveToCornerH.add(new CurvePoint(x(-50.70), y(11.70), 1.00, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        driveToCornerH.add(new CurvePoint(x(-54.54), y(50.04), 1.00, 0.40, 5.00, Math.toRadians(60.0), 0.60));
        driveToCornerH.add(new CurvePoint(x(-58.68), y(62.46), 1.00, 0.40, 5.00, Math.toRadians(60.0), 0.60));
        scheduler.add(new FollowPathCommand(driveToCornerH, fa(115), debug, 4)
                .withName("Drive In Bump 3"));

        scheduler.add(new WaitCommand(.3));

        ArrayList<CurvePoint> driveToCornerI = new ArrayList<>();
        driveToCornerI.add(new CurvePoint(x(-58.68), y(62.46), 1.00, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        driveToCornerI.add(new CurvePoint(x(-55.26), y(47.76), 1.00, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        scheduler.add(new FollowPathCommand(driveToCornerI, fa(-90), debug, 2)
                .withName("Drive Out Bump 3"));

        ArrayList<CurvePoint> driveToShoot4 = new ArrayList<>();
        driveToShoot4.add(new CurvePoint(x(-61.20), y(58.86), 0.40, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        driveToShoot4.add(new CurvePoint(x(-53.64), y(15.48), 1.00, 1.00, 10.00, Math.toRadians(60.0), 1.00));
        scheduler.add(new FollowPathCommand(driveToShoot4, fa(180), debug)
                .withName("Drive to Shoot spot 4"));

        commonFarTeardown();
    }

    public void buildAleTest() {
        boolean debug = true;
        scheduler.add(new SetInitialPoseCommand(x(-62.04), y(14.00), h(180.00)).withName("Start Pose"));
        ArrayList<CurvePoint> path1 = new ArrayList<>();
        path1.add(new CurvePoint(x(-62.04), y(14.00), 1.00, 1.00, 5.00, Math.toRadians(60.0), 1.00));
        path1.add(new CurvePoint(x(-54.90), y(11.88), 1.00, 1.00, 5.00, Math.toRadians(60.0), 1.00));
        path1.add(new CurvePoint(x(-16.56), y(1.44), 0.80, 1.00, 5.00, Math.toRadians(60.0), 1.00));
        scheduler.add(new FollowPathCommand(path1, fa(90.00), debug)
                .transitionImmediately()
                .withName("Drive to Shooting Spot"));

        scheduler.add(new WaitCommand(1.5));
        scheduler.add(new IntakeCommand(1.0));
        scheduler.add(new WaitCommand(1.5));
        scheduler.add(new IntakeCommand(-1.0));
        scheduler.add(new WaitCommand(1.5));
        scheduler.add(new IntakeCommand(0.0));
        ArrayList<CurvePoint> path2 = new ArrayList<>();
        path2.add(new CurvePoint(x(-16.56), y(1.44), 1.00, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        path2.add(new CurvePoint(x(-5.76), y(18.18), 1.00, 0.40, 7.50, Math.toRadians(60.0), 0.60));
        path2.add(new CurvePoint(x(-13.86), y(38.88), 1.00, 0.40, 6.30, Math.toRadians(60.0), 0.60));
        path2.add(new CurvePoint(x(-50.70), y(44.22), 1.00, 0.40, 5.00, Math.toRadians(60.0), 0.60));
        path2.add(new CurvePoint(x(-50.70), y(55.50), 1.00, 0.40, 5.00, Math.toRadians(60.0), 0.60));
        scheduler.add(new FollowPathCommand(path2, fa(115.00), debug)
                .transitionImmediately()
                .withName("Drive to Corner A"));

        scheduler.add(new WaitCommand(0.3));
        scheduler.add(new IntakeCommand(-1.0));
        scheduler.add(new WaitCommand(3.0));
        scheduler.add(new IntakeCommand(0.0).withName("Intake OFF"));
        ArrayList<CurvePoint> path3 = new ArrayList<>();
        path3.add(new CurvePoint(x(-50.70), y(55.50), 1.00, 0.40, 5.00, Math.toRadians(60.0), 0.60));
        path3.add(new CurvePoint(x(-62.04), y(14.00), 1.00, 1.00, 5.00, Math.toRadians(60.0), 1.00));
        scheduler.add(new FollowPathCommand(path3, fa(-90.00), debug)
                .transitionImmediately()
                .withName("Drive home"));
    }

    public void bioBuzzPracticeAuto() {
        boolean debug = true;
        scheduler.add(new SetInitialPoseCommand(x(-14.00), y(-61.00), h(90.00)));

        scheduler.add(new IntakeCommand(1.0));
        // 2. Drive to Shooting Spot
        ArrayList<CurvePoint> pathToShoot = new ArrayList<>();
        pathToShoot.add(new CurvePoint(x(-14.00), y(-61.00), 1.00, 1.00, 10, Math.toRadians(60.0), 1.00));
        pathToShoot.add(new CurvePoint(x(-12.00), y(-56.00), 1.00, 1.00, 10, Math.toRadians(60.0), 1.00));
        pathToShoot.add(new CurvePoint(x(58.00), y(-55.00), 0.60, 1.00, 10, Math.toRadians(60.0), 1.00));
        scheduler.add(new FollowPathCommand(pathToShoot, fa(90), debug)
                .withName("Drive to Shooting Spot"));

        scheduler.add(new WaitCommand(1.5));

        scheduler.add(new IntakeCommand(0.0));
        // 2. Drive to Shooting Spot
        ArrayList<CurvePoint> pathToHuman = new ArrayList<>();
        pathToHuman.add(new CurvePoint(x(58.00), y(-55.00), 0.60, 1.00, 10, Math.toRadians(60.0), 1.00));
        pathToHuman.add(new CurvePoint(x(-12.00), y(-56.00), 1.00, 1.00, 10, Math.toRadians(60.0), 1.00));
        pathToHuman.add(new CurvePoint(x(-14.00), y(-61.00), 1.00, 1.00, 10, Math.toRadians(60.0), 1.00));

        scheduler.add(new FollowPathCommand(pathToHuman, fa(-90), debug)
                .withName("Drive to Human Player"));

        scheduler.add(new WaitCommand(5));

        ArrayList<CurvePoint> driveToShoot = new ArrayList<>();
        driveToShoot.add(new CurvePoint(x(-14.00), y(-60.00), 0.60, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        driveToShoot.add(new CurvePoint(x(-4.14), y(-59.58), 0.60, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        driveToShoot.add(new CurvePoint(x(1.80), y(-56.88), 0.60, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        driveToShoot.add(new CurvePoint(x(4.86), y(-50.04), 0.70, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        driveToShoot.add(new CurvePoint(x(4.50), y(-15.18), 0.60, 0.40, 10.00, Math.toRadians(60.0), 0.60));

        scheduler.add(new FollowPathCommand(driveToShoot, Math.toRadians(90.0), true));

        scheduler.add(new IntakeCommand(-1.0));

        commonFarTeardown();
    }

    public void buildBioTestTwo() {
        boolean debug = true;

        scheduler.add(new SetInitialPoseCommand(x(-14.00), y(-61.00), h(90.00)).withName("Start Pose"));
        scheduler.add(new IntakeCommand(1.0));
        ArrayList<CurvePoint> path1 = new ArrayList<>();
        path1.add(new CurvePoint(x(-14.00), y(-61.00), 1.00, 1.00, 10.00, Math.toRadians(60.0), 1.00));
        path1.add(new CurvePoint(x(-12.00), y(-56.00), 1.00, 1.00, 10.00, Math.toRadians(60.0), 1.00));
        path1.add(new CurvePoint(x(-4.32), y(-25.92), 0.95, 1.00, 10.00, Math.toRadians(60.0), 1.00));
        path1.add(new CurvePoint(x(24.48), y(-18.72), 0.80, 1.00, 10.00, Math.toRadians(60.0), 1.00));
        path1.add(new CurvePoint(x(58.00), y(-55.00), 0.60, 1.00, 10.00, Math.toRadians(60.0), 1.00));
        scheduler.add(new FollowPathCommand(path1, fa(90.00), debug)
                .withName("Drive to Shooting Spot"));

        scheduler.add(new WaitCommand(1.5));
        scheduler.add(new IntakeCommand(0.0));
        ArrayList<CurvePoint> path2 = new ArrayList<>();
        path2.add(new CurvePoint(x(58.00), y(-55.00), 0.60, 1.00, 10.00, Math.toRadians(60.0), 1.00));
        path2.add(new CurvePoint(x(-12.00), y(-56.00), 1.00, 1.00, 10.00, Math.toRadians(60.0), 1.00));
        path2.add(new CurvePoint(x(-14.00), y(-61.00), 1.00, 1.00, 10.00, Math.toRadians(60.0), 1.00));
        scheduler.add(new FollowPathCommand(path2, fa(-90.00), debug)
                .withName("Drive to Human Player"));

        scheduler.add(new WaitCommand(5.0));
        ArrayList<CurvePoint> path3 = new ArrayList<>();
        path3.add(new CurvePoint(x(-14.00), y(-60.00), 0.60, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        path3.add(new CurvePoint(x(-4.14), y(-59.58), 0.60, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        path3.add(new CurvePoint(x(1.80), y(-56.88), 0.60, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        path3.add(new CurvePoint(x(4.86), y(-50.04), 0.70, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        path3.add(new CurvePoint(x(4.50), y(-15.18), 0.60, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        scheduler.add(new FollowPathCommand(path3, fa(90.00), debug)
                .withName("Drive"));

        scheduler.add(new IntakeCommand(-1.0));
        scheduler.add(new WaitCommand(2.5));
        ArrayList<CurvePoint> path4 = new ArrayList<>();
        path4.add(new CurvePoint(x(4.50), y(-15.18), 0.60, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        path4.add(new CurvePoint(x(4.86), y(-50.04), 0.70, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        path4.add(new CurvePoint(x(1.80), y(-56.88), 0.60, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        path4.add(new CurvePoint(x(-4.14), y(-59.58), 0.60, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        path4.add(new CurvePoint(x(-14.00), y(-60.00), 0.60, 0.40, 10.00, Math.toRadians(60.0), 0.60));
        scheduler.add(new FollowPathCommand(path4, fa(-90.00), debug)
                .withName("DriveBack"));

        scheduler.add(new IntakeCommand(0.0));
    }

    public void buildHuskyTest() {
        boolean debug = true;
        // Same start as the Garden sample, looking for pollen toward the garden
        scheduler.add(new SetInitialPoseCommand(x(61.50), y(-13.50), h(270.00)).withName("Start Pose"));
        scheduler.add(new SetIntakePositionCommand(Intake.IntakePosition.LOW));
        scheduler.add(new IntakeCommand(1.0, 0.33));
        scheduler.add(new AutoIntakeCommand(h(270.00), true, 5.0, 8.0, 60.0)
                .withName("Husky Drive"));
    }

    private void commonFarTeardown() {
        // teardown
    }
}
