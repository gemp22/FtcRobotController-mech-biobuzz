package org.firstinspires.ftc.teamcode.commands;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;


import java.util.Locale;

/**
 * Autonomous command to locate and intake balls using the intake camera.
 * Prioritizes clusters and uses PID-controlled rotation to point the robot at targets.
 * It stops before any part of the robot crosses into the other alliance's half, and stays away from the hives.
 * It does not run the intake: add SetIntakePositionCommand(LOW) and IntakeCommand before it.
 */
public class AutoIntakeCommand extends CommandBase {

    private enum State {
        ROTATING_TO_START, // New: Rotate to initial heading
        SEARCHING,   // Waiting for a ball to appear
        SCANNING,    // Rotating slowly to find a ball
        CHASING,     // Moving toward the ball using PID rotation
        BLIND_FINISH, // Driving the last bit after the ball is too close to see
        DONE
    }

    // --- Configuration Constants ---
    private static final double HEADING_TOLERANCE_DEGREES = 2.0;
    private static final double INITIAL_ROTATION_SPEED_MAX = 0.4;
    private static final double INITIAL_ROTATION_KP = 0.1; // Proportional gain for heading

    private static final double SCAN_ROTATION_SPEED = 0.25;
    private static final double SCAN_RANGE_DEGREES = 15.0;
    private static final double CHASE_DRIVE_SPEED = 1.00;
    private static final double SLOW_DRIVE_SPEED = 0.35;    // Near the ball, a wall or the hives
    private static final int SLOW_BALL_WIDTH = 40;          // Camera pixels: start slowing down (tune on the robot)
    private static final int CLOSE_BALL_WIDTH = 90;         // Camera pixels: fully slowed down (tune on the robot)
    private static final double SLOW_DOWN_DISTANCE = 24.0;  // Inches before the edge of the allowed area
    private static final double STUCK_SPEED = 2.0;          // Inches/second
    private static final double STUCK_SECONDS = 0.6;        // Not moving for this long means something blocks the robot
    private static final int CAMERA_CENTER_X = 160; // HuskyLens 320x240

    // PID for rotation (pointing at the ball)
    private static final double KP_ROTATION = 0.005;
    private static final double MAX_ROTATION_POWER = 0.4;

    // --- State Variables ---
    private State currentState = State.ROTATING_TO_START;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime globalTimer = new ElapsedTime();

    private Pose2D startPose;
    private double scanStartHeading;
    private boolean isScanningClockwise = true;

    // --- User Arguments ---
    private final double targetInitialHeading;
    private final boolean canScan;
    private final double searchTimeout;
    private final double blindDriveInches;
    private final double maxTotalDistance;

    private Drivetrain drivetrain;
    private Intake intake;

    // --- Allowed Area (robot center, inches): own half of the field, without the hives ---
    private static final double WALL_LIMIT = 63.0;     // The walls are at about 70.6
    private static final double HIVE_LIMIT = 35.0;     // The hive structure reaches about 25 from the field center

    // --- Center Line: no part of the robot may cross into the other alliance's half ---
    private static final double ROBOT_HALF_SIZE = 9.0;        // Inches from the center to the sides and back
    private static final double ROBOT_FRONT_REACH = 12.0;     // Inches from the center to the front of the lowered intake (measure on the robot)
    private static final double DRIVE_LINE_CLEARANCE = 3.0;   // Inches kept free when driving toward the line
    private static final double TURN_LINE_CLEARANCE = 0.5;    // Inches kept free when turning or driving away from it
    private static final double BRAKING_SECONDS = 0.25;       // Stops this much earlier, because the robot needs time to brake

    private Alliance.Color alliance = Alliance.Color.BLUE;
    private double lastTurnPower = 0.0;
    private double ballSpeed = CHASE_DRIVE_SPEED;
    private Pose2D blindStartPose;
    private final ElapsedTime stuckTimer = new ElapsedTime();

    /**
     * @param targetInitialHeading The heading the robot should reach before starting to look for balls.
     * @param canScan If true, the robot will sweep left/right if no ball is initially seen.
     * @param searchTimeout How long to wait/scan before giving up (seconds).
     * @param blindDriveInches How much further to drive once the ball is lost under the camera (inches).
     * @param maxTotalDistance Safety limit for total travel (inches).
     */
    public AutoIntakeCommand(double targetInitialHeading, boolean canScan, double searchTimeout, double blindDriveInches, double maxTotalDistance) {
        this.targetInitialHeading = targetInitialHeading;
        this.canScan = canScan;
        this.searchTimeout = searchTimeout;
        this.blindDriveInches = blindDriveInches;
        this.maxTotalDistance = maxTotalDistance;
    }

    public AutoIntakeCommand(double targetInitialHeading) {
        this(targetInitialHeading, true, 3.0, 8.0, 60.0); // Default values
    }

    @Override
    public void start(Drivetrain drivetrain, Intake intake, Shooter shooter, Turret turret) {
        this.drivetrain = drivetrain;
        this.intake = intake;
        this.alliance = shooter.getAlliance(); // Set by the OpMode for the whole robot
        this.lastTurnPower = 0.0;
        this.ballSpeed = CHASE_DRIVE_SPEED;

        intake.enableCameraSensing(true);

        this.startPose = drivetrain.getPose();
        this.currentState = State.ROTATING_TO_START;

        stateTimer.reset();
        globalTimer.reset();

        log(getName(), String.format(Locale.US, "Started Auto Intake. Initial Heading Target: %.1f", targetInitialHeading));
    }

    @Override
    public void update() {
        // Never cross into the other alliance's half, also while turning
        if (currentState != State.DONE && isTooCloseToCenterLine()) {
            log(getName(), "Reached the center line. Finishing.");
            drivetrain.stop();
            transitionTo(State.DONE);
            return;
        }

        // Safety checks while driving
        if (currentState == State.CHASING || currentState == State.BLIND_FINISH) {
            Pose2D p = drivetrain.getPose();
            if (!isAllowed(p.getX(DistanceUnit.INCH), p.getY(DistanceUnit.INCH))) {
                logError(getName(), String.format(Locale.US, "Left the allowed area (X:%.1f, Y:%.1f). Terminating.", p.getX(DistanceUnit.INCH), p.getY(DistanceUnit.INCH)));
                transitionTo(State.DONE);
                return;
            }
            if (isStuck()) {
                log(getName(), "Robot stopped moving, probably against a wall. Finishing.");
                transitionTo(State.DONE);
                return;
            }
        }

        // Safety check for total distance moved
        if (getDistanceMoved() > maxTotalDistance) {
            logError(getName(), "Max distance reached! Terminating.");
            currentState = State.DONE;
            return;
        }

        switch (currentState) {
            case ROTATING_TO_START:
                double currentHeading = drivetrain.getPose().getHeading(AngleUnit.DEGREES);
                // Normalize error to [-180, 180] to find the shortest rotation path
                double headingError = AngleUnit.normalizeDegrees(targetInitialHeading - currentHeading);

                if (Math.abs(headingError) < HEADING_TOLERANCE_DEGREES) {
                    drivetrain.stop();
                    // Set the scan reference to the actual heading we reached
                    this.scanStartHeading = drivetrain.getPose().getHeading(AngleUnit.DEGREES);
                    transitionTo(State.SEARCHING);
                } else {
                    double rotPower = Range.clip(headingError * INITIAL_ROTATION_KP, -INITIAL_ROTATION_SPEED_MAX, INITIAL_ROTATION_SPEED_MAX);
                    drivetrain.drive(0, 0, rotPower);
                }
                break;

            case SEARCHING:
                if (intake.isBallInFront()) {
                    transitionTo(State.CHASING);
                } else if (stateTimer.seconds() > 0.5) {
                    if (canScan) transitionTo(State.SCANNING);
                    else if (stateTimer.seconds() > searchTimeout) transitionTo(State.DONE);
                }
                break;

            case SCANNING:
                if (intake.isBallInFront()) {
                    transitionTo(State.CHASING);
                    return;
                }

                if (stateTimer.seconds() > searchTimeout) {
                    log(getName(), "Scan timeout - no balls found.");
                    transitionTo(State.DONE);
                    return;
                }

                double scanHeading = drivetrain.getPose().getHeading(AngleUnit.DEGREES);
                double delta = AngleUnit.normalizeDegrees(scanHeading - scanStartHeading);

                if (isScanningClockwise && delta < -SCAN_RANGE_DEGREES) isScanningClockwise = false;
                else if (!isScanningClockwise && delta > SCAN_RANGE_DEGREES) isScanningClockwise = true;

                double scanRotPower = isScanningClockwise ? -SCAN_ROTATION_SPEED : SCAN_ROTATION_SPEED;
                drivetrain.drive(0, 0, scanRotPower);
                break;

            case CHASING:
                if (!intake.isBallInFront() && intake.lastBallTime() > 300) {
                    log(getName(), "Target lost close-up. Finishing blind.");
                    transitionTo(State.BLIND_FINISH);
                    return;
                }

                // If the ball flickers out of view, keep the last steering instead of using an invalid position
                if (intake.isBallInFront()) {
                    double error = CAMERA_CENTER_X - intake.getFrontBallPositionX();
                    lastTurnPower = Range.clip(error * KP_ROTATION, -MAX_ROTATION_POWER, MAX_ROTATION_POWER);
                    ballSpeed = speedForBallWidth(intake.getFrontBallWidth());
                }
                drivetrain.drive(Math.min(ballSpeed, speedForArea()), 0, lastTurnPower);
                break;

            case BLIND_FINISH:
                drivetrain.drive(SLOW_DRIVE_SPEED, 0, 0);
                if (distanceFrom(blindStartPose) >= blindDriveInches) {
                    transitionTo(State.DONE);
                }
                break;

            case DONE:
                drivetrain.stop();
                break;
        }
    }

    /**
     * Checks a field position against the allowed area. Blue's half is negative Y, red's is positive Y.
     */
    private boolean isAllowed(double x, double y) {
        double depth = depthInOwnHalf(y);
        boolean insideWalls = Math.abs(x) <= WALL_LIMIT && depth <= WALL_LIMIT;
        boolean nearHives = Math.abs(x) < HIVE_LIMIT && depth < HIVE_LIMIT;
        return insideWalls && !nearHives;
    }

    /**
     * Distance from the center line into our own half. Negative means the other alliance's half.
     */
    private double depthInOwnHalf(double y) {
        return (alliance == Alliance.Color.RED) ? y : -y;
    }

    /**
     * Distance from the center line to the closest corner of the robot, including the lowered intake.
     */
    private double centerLineClearance() {
        Pose2D pose = drivetrain.getPose();
        double heading = pose.getHeading(AngleUnit.RADIANS);
        double clearance = Double.MAX_VALUE;
        for (double forward : new double[]{ROBOT_FRONT_REACH, -ROBOT_HALF_SIZE}) {
            for (double left : new double[]{ROBOT_HALF_SIZE, -ROBOT_HALF_SIZE}) {
                double cornerY = pose.getY(DistanceUnit.INCH) + forward * Math.sin(heading) + left * Math.cos(heading);
                clearance = Math.min(clearance, depthInOwnHalf(cornerY));
            }
        }
        return clearance;
    }

    /**
     * How directly the robot faces the center line: 1 = straight at it, 0 = along it, -1 = away from it.
     */
    private double facingCenterLine() {
        return -depthInOwnHalf(Math.sin(drivetrain.getPose().getHeading(AngleUnit.RADIANS)));
    }

    private boolean isTooCloseToCenterLine() {
        boolean driving = currentState == State.CHASING || currentState == State.BLIND_FINISH;
        double needed = (driving && facingCenterLine() > 0) ? DRIVE_LINE_CLEARANCE : TURN_LINE_CLEARANCE;
        double speedTowardLine = Math.max(0.0, -depthInOwnHalf(drivetrain.getLinearVelocity().yVeloc));
        return centerLineClearance() - speedTowardLine * BRAKING_SECONDS < needed;
    }

    /**
     * Slows down when driving straight ahead would soon leave the allowed area.
     */
    private double speedForArea() {
        Pose2D pose = drivetrain.getPose();
        double heading = pose.getHeading(AngleUnit.RADIANS);
        double lineRoom = centerLineClearance() - DRIVE_LINE_CLEARANCE;
        for (double d = 0; d < SLOW_DOWN_DISTANCE; d += 2.0) {
            if (d * facingCenterLine() > Math.max(0.0, lineRoom) || !isAllowed(pose.getX(DistanceUnit.INCH) + d * Math.cos(heading),
                    pose.getY(DistanceUnit.INCH) + d * Math.sin(heading))) {
                return SLOW_DRIVE_SPEED + (CHASE_DRIVE_SPEED - SLOW_DRIVE_SPEED) * d / SLOW_DOWN_DISTANCE;
            }
        }
        return CHASE_DRIVE_SPEED;
    }

    /**
     * Slows down as the ball gets bigger in the camera, meaning closer.
     */
    private double speedForBallWidth(int width) {
        double closeness = Range.clip((double) (width - SLOW_BALL_WIDTH) / (CLOSE_BALL_WIDTH - SLOW_BALL_WIDTH), 0.0, 1.0);
        return CHASE_DRIVE_SPEED - closeness * (CHASE_DRIVE_SPEED - SLOW_DRIVE_SPEED);
    }

    private boolean isStuck() {
        double speed = Math.hypot(drivetrain.getLinearVelocity().xVeloc, drivetrain.getLinearVelocity().yVeloc);
        if (speed > STUCK_SPEED) {
            stuckTimer.reset();
        }
        return stuckTimer.seconds() > STUCK_SECONDS;
    }

    private void transitionTo(State newState) {
        log(getName(), String.format(Locale.US, "State: %s -> %s", currentState, newState));
        currentState = newState;
        stateTimer.reset();
        stuckTimer.reset();
        if (newState == State.BLIND_FINISH) {
            blindStartPose = drivetrain.getPose();
        }
    }

    private double getDistanceMoved() {
        return distanceFrom(startPose);
    }

    private double distanceFrom(Pose2D from) {
        Pose2D current = drivetrain.getPose();
        return Math.hypot(current.getX(DistanceUnit.INCH) - from.getX(DistanceUnit.INCH),
                current.getY(DistanceUnit.INCH) - from.getY(DistanceUnit.INCH));
    }

    @Override
    public boolean isFinished() {
        return currentState == State.DONE || globalTimer.seconds() > 12.0; // Increased timeout for initial rotation
    }

    @Override
    public void end() {
        if (intake != null) {
            intake.enableCameraSensing(false);
        }
        if (drivetrain != null) {
            drivetrain.stop();
        }
        log(getName(), "Finished.");
    }
}