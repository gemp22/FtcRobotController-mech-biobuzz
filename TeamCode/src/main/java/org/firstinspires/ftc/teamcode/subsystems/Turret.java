package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.LimelightClusterTracker;
import org.firstinspires.ftc.teamcode.util.pid.PIDController;

import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

/**
 * The Turret subsystem manages rotary positioning of the turret using a CRServo
 * and an encoder with PID/PIDF control and vision tracking via LimelightClusterTracker.
 */
public class Turret {

    // --- ENUMS & CONSTANTS ---

    /**
     * Enumeration representing the active control mode of the turret.
     */
    public enum ControlMode {
        MANUAL,
        POSITION,
        LIMELIGHT_TRACKING
    }

    /**
     * Sub-modes / tracking source for LIMELIGHT_TRACKING.
     */
    public enum TrackingSource {
        LIMELIGHT,
        ODOMETRY
    }

    /**
     * Enumeration representing selectable BIOBUZZ AprilTag cluster targets.
     */
    public enum AprilTags {
        RED_FAR,
        RED_NEAR,
        BLUE_NEAR,
        BLUE_FAR
    }

    // Mechanical & tracking constants
    private static final double TICKS_PER_DEGREE = 83.43; // Turret rotation encoder scaling
    private static final double MAX_ANGLE_DEG = 180.0; // Max rotation in either direction from zero
    private static final int MAX_POSITION_TICKS = (int) Math.round(MAX_ANGLE_DEG * TICKS_PER_DEGREE);
    private static final int MIN_POSITION_TICKS = -MAX_POSITION_TICKS;
    private static final double MANUAL_DEADBAND = 0.05;

    // BIOBUZZ AprilTag cluster IDs (4 tags per cluster)
    private static final int[] RED_FIELD_TAG_IDS = {30, 31, 32, 33};
    private static final int[] RED_AUDIENCE_TAG_IDS = {34, 35, 36, 37};
    private static final int[] BLUE_AUDIENCE_TAG_IDS = {38, 39, 40, 41};
    private static final int[] BLUE_FIELD_TAG_IDS = {42, 43, 44, 45};

    // Cluster scoring orientation & visibility thresholds
    private static final double MAX_UPRIGHT_ROLL_DEG = 90.0;
    private static final double MIN_CLUSTER_VISIBILITY = 0.25;


    // --- HARDWARE & CONTROLLERS ---

    private final CRServo turretServo;
    private final DcMotorEx turretEncoder;
    private final TouchSensor zeroLimitSwitch;
    private Limelight3A limelight;
    private final LimelightClusterTracker clusterTracker;

//    private final PIDController pidController = new PIDController(0.00001, 0.00004, 0.000005, 0.09);
    private final PIDController pidController = new PIDController(0.000037, 0.00000, 0.000000, 0.09);


    // --- STATE VARIABLES ---

    // Subsystem & vision state
    private ControlMode controlMode = ControlMode.MANUAL;
    private TrackingSource trackingSource = TrackingSource.LIMELIGHT;
    private AprilTags selectedCluster = AprilTags.BLUE_NEAR;

    // Position & inversion state
    private int targetPosition = 0;
    private int encoderOffset = 0;
    private boolean isServoInverted = false;
    private boolean isEncoderInverted = false;
    private boolean wasZeroSwitchPressed = false;

    // Power, deadband & tolerance parameters
    private double manualPower = 0.0;
    private int tolerance = 400; // Ticks

    // Limelight tracking state & tuning
    private double limelightKP = 0.018;
    private double limelightKD = 0.003;
    private double limelightDeadbandDeg = 1.0;


    // --- CONSTRUCTOR ---

    /**
     * Constructs the Turret subsystem and maps hardware components from RobotHardware.
     * @param robot The initialized RobotHardware instance containing hardware mappings.
     */
    public Turret(RobotHardware robot) {
        this.turretServo = robot.turretServo;
        this.turretEncoder = robot.turretEncoder;
        this.zeroLimitSwitch = robot.turretTouchSensor;

        this.turretEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        this.encoderOffset = this.turretEncoder.getCurrentPosition();

        pidController.setOutputBounds(-1.0, 1.0);
        pidController.setTolerance(tolerance);

        this.limelight = robot.limelight;
        if (this.limelight != null) {
            this.limelight.pipelineSwitch(0);
            this.limelight.start();
            this.clusterTracker = new LimelightClusterTracker(robot.limelight);
        } else {
            this.clusterTracker = null;
        }
    }


    // --- SUBSYSTEM LIFECYCLE & UPDATE METHODS ---

    /**
     * Periodic update method. Re-zeros on the center limit switch edge and runs tracking, manual, or PID control.
     */
    public void update() {
        if (clusterTracker != null) {
            clusterTracker.update();
        }

        boolean isZeroSwitchPressed = isZeroSwitchPressed();
        // Re-zero on rising edge since the switch sits at the center and does not stop rotation
        if (isZeroSwitchPressed && !wasZeroSwitchPressed) {
            resetEncoders();
        }
        wasZeroSwitchPressed = isZeroSwitchPressed;

        int currentPos = getTurretPosition();
        targetPosition = clampPositionTicks(targetPosition);

        // 1. Limelight tracking using LimelightClusterTracker
        if (controlMode == ControlMode.LIMELIGHT_TRACKING) {
            if (trackingSource == TrackingSource.LIMELIGHT && clusterTracker != null) {
                LimelightClusterTracker.ClusterPositionResult pos = clusterTracker.getClusterPosition();
                if (pos != null && pos.isValid()) {
                    double tx = pos.getTx();
                    targetPosition = currentPos + (int) Math.round(tx * TICKS_PER_DEGREE);
                    targetPosition = clampPositionTicks(targetPosition);
                    pidController.setTarget(targetPosition);
                } else {
                    // Hold current position when position is not valid
                    // TODO: Implement odometry-based fallback when Limelight result is not valid
                }
            } else {
                // TODO: Implement odometry-based fallback when trackingSource == ODOMETRY
            }
        }

        // 2. Manual power override
        if (controlMode == ControlMode.MANUAL) {
            double power = applySoftwareLimitPower(currentPos, manualPower);
            if (turretServo != null) turretServo.setPower(Range.clip(power, -1.0, 1.0));
            return;
        }

        // 3. PID position control output to CRServo (used by POSITION and LIMELIGHT_TRACKING)
        int error = targetPosition - currentPos;
        double output = 0.0;

//        if (Math.abs(error) > tolerance) {
//            output = pidController.calculate(currentPos, targetPosition);
//        } else {
//             pidController.calculate(currentPos, targetPosition);
//        }
        output = pidController.calculate(currentPos, targetPosition);

        output = applySoftwareLimitPower(currentPos, output);

        if (turretServo != null) {
            turretServo.setPower(Range.clip(output, -1.0, 1.0));
        }
    }

    /**
     * Stops turret motion and clears manual power.
     */
    public void stop() {
        manualPower = 0.0;
        if (turretServo != null) {
            turretServo.setPower(0.0);
        }
    }


    // --- STATE & GET STATE METHODS ---

    // Control mode state
    public void setControlMode(ControlMode mode) {
        this.controlMode = mode;
    }

    public ControlMode getControlMode() {
        return controlMode;
    }

    public void setTrackingSource(TrackingSource source) {
        this.trackingSource = source;
    }

    public TrackingSource getTrackingSource() {
        return trackingSource;
    }

    public boolean isManualMode() {
        return controlMode == ControlMode.MANUAL;
    }

    public void startLimelightTracking() {
        this.controlMode = ControlMode.LIMELIGHT_TRACKING;
        if (limelight != null) {
            limelight.start();
        }
    }

    // --- LimelightClusterTracker public exposure methods ---

    public void startLimelightDetecting() {
        if (clusterTracker != null) {
            clusterTracker.startDetecting();
        }
    }

    public void setLimelightAllianceToTrack(Alliance.Color alliance) {
        if (clusterTracker != null) {
            clusterTracker.setAllianceToTrack(alliance);
        }
    }

    public LimelightClusterTracker.ClusterPositionResult getLimelightClusterPosition() {
        return clusterTracker != null ? clusterTracker.getClusterPosition() : new LimelightClusterTracker.ClusterPositionResult(false, 0.0, 0.0);
    }

    public LimelightClusterTracker.UpwardCluster getLimelightUpwardCluster() {
        return clusterTracker != null ? clusterTracker.getUpwardCluster() : LimelightClusterTracker.UpwardCluster.UNKNOWN;
    }

    public LimelightClusterTracker.DetectionResult getLimelightDetectionResult() {
        return clusterTracker != null ? clusterTracker.getDetectionResult() : new LimelightClusterTracker.DetectionResult(Alliance.Color.UNKNOWN, Alliance.Quadrant.UNKNOWN);
    }

    public LimelightClusterTracker getClusterTracker() {
        return clusterTracker;
    }

    // AprilTag cluster selection & tracking state
    public void setSelectedCluster(AprilTags cluster) {
        this.selectedCluster = cluster;
    }

    public AprilTags getSelectedCluster() {
        return selectedCluster;
    }

    public void cycleSelectedCluster() {
        AprilTags[] values = AprilTags.values();
        this.selectedCluster = values[(selectedCluster.ordinal() + 1) % values.length];
    }

    public void trackSelectedCluster(AprilTagProcessor aprilTag) {
        if (aprilTag == null) return;

        int[] targetTagIds = getTargetTagIds(selectedCluster);
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();

        // Prefer a right-side-up, scorable cluster detection first
        for (AprilTagDetection detection : currentDetections) {
            if (detection instanceof AprilTagClusterDetection && isScorableCluster(detection)) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                if (matchesSelectedCluster(cluster)) {
                    aimAtBearing(detection.ftcPose.bearing);
                    return;
                }
            }
        }

        // Fallback to averaging right-side-up single detections if any are returned
        double totalBearing = 0.0;
        int count = 0;

        for (AprilTagDetection detection : currentDetections) {
            if (detection instanceof AprilTagSingleDetection && isUprightPose(detection)) {
                AprilTagSingleDetection singleDet = (AprilTagSingleDetection) detection;
                for (int targetId : targetTagIds) {
                    if (singleDet.id == targetId) {
                        totalBearing += singleDet.ftcPose.bearing;
                        count++;
                        break;
                    }
                }
            }
        }

        if (count > 0) {
            aimAtBearing(totalBearing / count);
        }
    }

    public void trackClusterWithAprilTagProcessor(AprilTagProcessor aprilTag) {
        trackSelectedCluster(aprilTag);
    }

    public boolean hasTarget() {
        if (clusterTracker != null) {
            LimelightClusterTracker.ClusterPositionResult pos = clusterTracker.getClusterPosition();
            if (pos != null && pos.isValid()) {
                return true;
            }
        }
        if (limelight == null) return false;
        LLResult result = limelight.getLatestResult();
        return result != null && result.isValid();
    }

    // Position & manual power state
    public void setTargetPosition(int target) {
        this.controlMode = ControlMode.POSITION;
        this.targetPosition = clampPositionTicks(target);
        this.pidController.setTarget(this.targetPosition);
        this.pidController.reset();
    }

    public void setTargetAngleDeg(double angleDeg) {
        int targetTicks = (int) Math.round(angleDeg * TICKS_PER_DEGREE);
        setTargetPosition(targetTicks);
    }

    public int getTargetPosition() {
        return targetPosition;
    }

    public void holdPosition() {
        int currentPos = clampPositionTicks(getTurretPosition());
        this.targetPosition = currentPos;
        this.controlMode = ControlMode.POSITION;
        this.manualPower = 0.0;
        this.pidController.setTarget(this.targetPosition);
    }

    public void setPower(double power) {
        if (Math.abs(power) > MANUAL_DEADBAND) {
            this.controlMode = ControlMode.MANUAL;
            this.manualPower = Range.clip(power, -1.0, 1.0);
        } else if (controlMode == ControlMode.MANUAL) {
            this.manualPower = 0.0;
        }
    }

    public void setManualPower(double power) {
        if (Math.abs(power) > MANUAL_DEADBAND) {
            this.controlMode = ControlMode.MANUAL;
            this.manualPower = Range.clip(power, -1.0, 1.0);
        } else if (controlMode == ControlMode.MANUAL) {
            this.manualPower = 0.0;
        }
    }

    public double getManualPower() {
        return manualPower;
    }

    public boolean atTarget() {
        return Math.abs(targetPosition - getTurretPosition()) <= tolerance;
    }


    // --- TESTING, DIAGNOSTICS & TELEMETRY METHODS ---

    // Cluster pose & matching helpers
    private int[] getTargetTagIds(AprilTags cluster) {
        switch (cluster) {
            case RED_FAR:    return RED_FIELD_TAG_IDS;
            case RED_NEAR: return RED_AUDIENCE_TAG_IDS;
            case BLUE_NEAR: return BLUE_AUDIENCE_TAG_IDS;
            case BLUE_FAR:   return BLUE_FIELD_TAG_IDS;
            default:           return new int[]{};
        }
    }

    private boolean isUprightPose(AprilTagDetection detection) {
        return detection != null
                && detection.ftcPose != null
                && Math.abs(detection.ftcPose.roll) < MAX_UPRIGHT_ROLL_DEG;
    }

    private boolean isScorableCluster(AprilTagDetection detection) {
        if (!(detection instanceof AprilTagClusterDetection) || !isUprightPose(detection)) {
            return false;
        }
        AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
        return cluster.percentClusterFound >= MIN_CLUSTER_VISIBILITY;
    }

    private boolean matchesSelectedCluster(AprilTagClusterDetection cluster) {
        if (cluster.metadata != null && cluster.metadata.name != null) {
            String nameUpper = cluster.metadata.name.toUpperCase();
            switch (selectedCluster) {
                case RED_FAR:
                    return nameUpper.contains("RED") && (nameUpper.contains("FIELD") || nameUpper.contains("FAR"));
                case RED_NEAR:
                    return nameUpper.contains("RED") && (nameUpper.contains("AUDIENCE") || nameUpper.contains("NEAR"));
                case BLUE_NEAR:
                    return nameUpper.contains("BLUE") && (nameUpper.contains("AUDIENCE") || nameUpper.contains("NEAR"));
                case BLUE_FAR:
                    return nameUpper.contains("BLUE") && (nameUpper.contains("FIELD") || nameUpper.contains("FAR"));
                default:
                    return false;
            }
        }
        return false;
    }

    private void aimAtBearing(double bearingDeg) {
        int currentPos = getTurretPosition();
        int targetTicks = currentPos + (int) Math.round(bearingDeg * TICKS_PER_DEGREE);
        setTargetPosition(targetTicks);
    }

    // Limit switch & encoder calibration
    public boolean isZeroSwitchPressed() {
        return zeroLimitSwitch != null && zeroLimitSwitch.isPressed();
    }

    public int getRawEncoderPosition() {
        return turretEncoder.getCurrentPosition();
    }

    public int getTurretPosition() {
        int delta = turretEncoder.getCurrentPosition() - encoderOffset;
        return isEncoderInverted ? -delta : delta;
    }

    public double getTurretAngleDeg() {
        return getTurretPosition() / TICKS_PER_DEGREE;
    }

    public void resetEncoders() {
        encoderOffset = turretEncoder.getCurrentPosition();
        pidController.reset();
    }

    public void setServoInverted(boolean inverted) {
        this.isEncoderInverted = inverted;
        holdPosition();
        pidController.reset();
    }

    public boolean isServoInverted() {
        return isServoInverted;
    }

    public void setEncoderInverted(boolean inverted) {
        this.isEncoderInverted = inverted;
    }

    public boolean isEncoderInverted() {
        return isEncoderInverted;
    }

    // PIDF & deadband tuning
    public PIDController getPidController() {
        return pidController;
    }

    public void setPIDFCoefficients(double kP, double kI, double kD, double kF) {
        pidController.setPIDF(kP, kI, kD, kF);
    }

    public void incrementP(double delta) { pidController.setP(pidController.getP() + delta); }
    public void incrementI(double delta) { pidController.setI(pidController.getI() + delta); }
    public void incrementD(double delta) { pidController.setD(pidController.getD() + delta); }
    public void incrementF(double delta) { pidController.setF(pidController.getF() + delta); }

    public double getkP() { return pidController.getP(); }
    public double getkI() { return pidController.getI(); }
    public double getkD() { return pidController.getD(); }
    public double getkF() { return pidController.getF(); }

    public int getTolerance() { return tolerance; }
    public void setTolerance(int ticks) {
        tolerance = Math.max(0, ticks);
        pidController.setTolerance(tolerance);
    }

    // Limelight tuning getters & setters
    public double getLimelightKP() { return limelightKP; }
    public void setLimelightKP(double kP) { limelightKP = kP; }
    public void incrementLimelightKP(double delta) { limelightKP = Math.max(0.0, limelightKP + delta); }

    public double getLimelightKD() { return limelightKD; }
    public void setLimelightKD(double kD) { limelightKD = kD; }
    public void incrementLimelightKD(double delta) { limelightKD = Math.max(0.0, limelightKD + delta); }

    public double getLimelightDeadbandDeg() { return limelightDeadbandDeg; }
    public void setLimelightDeadbandDeg(double deg) { limelightDeadbandDeg = Math.max(0.1, deg); }
    public void incrementLimelightDeadbandDeg(double delta) { setLimelightDeadbandDeg(limelightDeadbandDeg + delta); }

    // Software travel limit helpers
    private int clampPositionTicks(int positionTicks) {
        return Range.clip(positionTicks, MIN_POSITION_TICKS, MAX_POSITION_TICKS);
    }

    private double applySoftwareLimitPower(int currentPos, double power) {
        if (currentPos >= MAX_POSITION_TICKS && power > 0.0) {
            return 0.0;
        }
        if (currentPos <= MIN_POSITION_TICKS && power < 0.0) {
            return 0.0;
        }
        return power;
    }

    // Telemetry
    public void addTelemetry(Telemetry telemetry) {
        int currentPos = getTurretPosition();
        int error = targetPosition - currentPos;
        double currentDeg = currentPos / TICKS_PER_DEGREE;
        double targetDeg = targetPosition / TICKS_PER_DEGREE;
        double errorDeg = error / TICKS_PER_DEGREE;

        telemetry.addLine("\n=== TURRET SUBSYSTEM DIAGNOSTICS ===");
        telemetry.addData("Turret Control Mode", controlMode);
        telemetry.addData("Tracking Source", trackingSource);
        telemetry.addData("Turret Servo Status", turretServo != null ? "CONNECTED" : "NOT FOUND");
        telemetry.addData("Turret Encoder Status", turretEncoder != null ? "FOUND (" + turretEncoder.getDeviceName() + ")" : "NOT FOUND");
        telemetry.addData("Zero Limit Switch", zeroLimitSwitch != null ? (isZeroSwitchPressed() ? "PRESSED" : "RELEASED") : "NOT FOUND");

        telemetry.addLine("\n--- POSITION & TARGETING ---");
        telemetry.addData("Target Position", "%d ticks (%.1f deg)", targetPosition, targetDeg);
        telemetry.addData("Current Position", "%d ticks (%.1f deg)", currentPos, currentDeg);
        telemetry.addData("Position Error", "%d ticks (%.1f deg)", error, errorDeg);
        telemetry.addData("Target Reached", atTarget() ? "YES (within tolerance)" : "NO (moving)");

        telemetry.addData("Raw Encoder Value", getRawEncoderPosition());
        telemetry.addData("Encoder Zero Offset", encoderOffset);

        telemetry.addLine("\n--- PIDF TUNING & DRIVE POWER ---");
        telemetry.addData("Servo Drive Power", "%.3f", turretServo != null ? turretServo.getPower() : 0.0);
        telemetry.addData("Commanded Manual Power", "%.3f", manualPower);
        telemetry.addData("PIDF Coefficients", "P: %.7f | I: %.7f | D: %.7f | F: %.7f",
                        pidController.getP(), pidController.getI(), pidController.getD(), pidController.getF());
        telemetry.addData("Position Tolerance", "%d ticks", tolerance);

        telemetry.addLine("\n=== VISION & LIMELIGHT LIVE FEED ===");
        telemetry.addData("Limelight Hardware", limelight != null ? "CONNECTED" : "NOT FOUND");
        if (clusterTracker != null) {
            LimelightClusterTracker.ClusterPositionResult pos = clusterTracker.getClusterPosition();
            telemetry.addData("Cluster Tracker Mode", clusterTracker.getMode());
            telemetry.addData("Tracked Alliance", clusterTracker.getTrackedAlliance());
            telemetry.addData("Cluster Valid", pos.isValid());
            telemetry.addData("Cluster TX", "%.2f deg", pos.getTx());
            telemetry.addData("Cluster Dist", "%.2f in", pos.getDistanceInches());
            telemetry.addData("Upward Cluster", clusterTracker.getUpwardCluster());
        }
    }
}
