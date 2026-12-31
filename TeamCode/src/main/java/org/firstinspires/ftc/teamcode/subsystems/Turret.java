package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.LimelightClusterTracker;
import org.firstinspires.ftc.teamcode.util.SmallChangeFilter;
import org.firstinspires.ftc.teamcode.util.UdpClientPlot;
import org.firstinspires.ftc.teamcode.util.pid.PIDFVController;

import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;
import java.util.Locale;

/**
 * The Turret subsystem manages rotary positioning of the turret using a CRServo
 * and an encoder with PIDFV control and vision tracking via LimelightClusterTracker.
 * Position and target values are in angle degrees.
 */
public class Turret {

    // --- ENUMS & CONSTANTS ---

    /**
     * Enumeration representing the active control mode of the turret.
     */
    public enum ControlMode {
        MANUAL,
        POSITION,
        LIMELIGHT_TRACKING,
        ODO_TRACKING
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
    private static final double MIN_ANGLE_DEG = -180.0;
    private static final double MANUAL_DEADBAND = 0.05;
    private static final double MIN_POWER_CHANGE = 0.002; // Smaller power changes are not sent to the servo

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

    private final PIDFVController pidController = new PIDFVController(0.003, 0.0, 0.0004, 0.079, 0.001);
    private final ElapsedTime velocityTimer = new ElapsedTime();
    private double lastTargetPosition = 0.0;
    private final SmallChangeFilter powerFilter = new SmallChangeFilter(MIN_POWER_CHANGE);


    // --- STATE VARIABLES ---

    // Subsystem & vision state
    private ControlMode controlMode = ControlMode.MANUAL;
    private TrackingSource trackingSource = TrackingSource.LIMELIGHT;
    private AprilTags selectedCluster = AprilTags.BLUE_NEAR;
    private Alliance.Color trackedAlliance = Alliance.Color.UNKNOWN;

    // Position & inversion state (in degrees)
    private double targetPosition = 0.0;
    private int encoderOffset = 0;
    private boolean isEncoderInverted = false;
    private boolean wasZeroSwitchPressed = false;

    // Power, deadband & tolerance parameters (in degrees)
    private double manualPower = 0.0;
    private double tolerance = 3.0; // Degrees

    // Debugging (UDP plot client)
    private boolean isDebugEnabled = false;
    private UdpClientPlot plotClient;
    private String plotClientHost = "192.168.43.100";
    private int plotClientPort = 7778;

    private double tx = 0.0;

    public void startOdoTracking() {
        this.controlMode = ControlMode.ODO_TRACKING;
    }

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

        pidController.setInputRangePID(MIN_ANGLE_DEG, MAX_ANGLE_DEG);
        pidController.setOutputRangePID(-1.0, 1.0);
        pidController.setThresholdValuePID(tolerance / (MAX_ANGLE_DEG - MIN_ANGLE_DEG) * 100.0);

        this.limelight = robot.limelight;
        this.limelight.pipelineSwitch(0);
        this.limelight.start();
        this.clusterTracker = new LimelightClusterTracker(robot.limelight);
    }


    // --- SUBSYSTEM LIFECYCLE & UPDATE METHODS ---

    /**
     * Periodic update method with Drivetrain parameter for odometry tracking.
     */
    public void update(Drivetrain drivetrain) {
        // Odometry aiming does not use the camera, so stop polling it unless it is still detecting the alliance
        clusterTracker.setPaused(controlMode == ControlMode.ODO_TRACKING
                && clusterTracker.getMode() != LimelightClusterTracker.Mode.DETECTING);
        clusterTracker.update();

        boolean isZeroSwitchPressed = isZeroSwitchPressed();
        // Re-zero on rising edge since the switch sits at the center and does not stop rotation
        if (isZeroSwitchPressed && !wasZeroSwitchPressed) {
            resetEncoders();
        }
        wasZeroSwitchPressed = isZeroSwitchPressed;

        double currentPos = getTurretPosition();
        targetPosition = clampPositionDeg(targetPosition);

        // 1. Limelight tracking using LimelightClusterTracker
        if (controlMode == ControlMode.LIMELIGHT_TRACKING) {
            if (trackingSource == TrackingSource.LIMELIGHT) {
                // NEW: Using tx-only cluster tracking without Z (assuming tags separated by 3 deg each)
                LimelightClusterTracker.ClusterPositionResult pos = clusterTracker.getClusterPositionTxOnly();
                if (pos != null && pos.isValid()) {
                    tx = pos.getTx();
                    targetPosition = currentPos + tx;
//                    targetPosition = currentPos - tx;
                    targetPosition = clampPositionDeg(targetPosition);
                    pidController.setSetPointPID(targetPosition);
                } else {
                    // Hold current position when position is not valid
                }
            } else {
                // TODO: Implement odometry-based fallback when trackingSource == ODOMETRY
            }
        } else if (controlMode == ControlMode.ODO_TRACKING) {
            double angleToHive = drivetrain.getAngleToHive(trackedAlliance);
            targetPosition = clampPositionDeg(angleToHive);
            pidController.setSetPointPID(targetPosition);
        }

        // Calculate target velocity (setpoint rate) for PIDFVController velocity feedforward
        double targetDelta = targetPosition - lastTargetPosition;
        while (targetDelta > 180.0) targetDelta -= 360.0;
        while (targetDelta <= -180.0) targetDelta += 360.0;

        double dt = velocityTimer.seconds();
        velocityTimer.reset();
        if (dt <= 0.0 || dt > 1.0) dt = 0.001;

        double targetVelocity = Range.clip(targetDelta / dt, -500.0, 500.0);
        lastTargetPosition = targetPosition;

        // 2. Manual power override
        if (controlMode == ControlMode.MANUAL) {
            double power = applySoftwareLimitPower(currentPos, manualPower);
            if (turretServo != null) turretServo.setPower(powerFilter.apply(Range.clip(power, -1.0, 1.0)));

            if (isDebugEnabled && plotClient != null) {
                sendDebugPlot(targetPosition, currentPos, power, targetVelocity);
            }
            return;
        }

        // 3. PIDFV position control output to CRServo (used by POSITION, LIMELIGHT_TRACKING, and ODO_TRACKING)
        double output = pidController.getComputedOutputPID(currentPos, targetVelocity);
        output = applySoftwareLimitPower(currentPos, output);

        if (turretServo != null) {
            turretServo.setPower(powerFilter.apply(Range.clip(output, -1.0, 1.0)));
        }

        if (isDebugEnabled && plotClient != null) {
            sendDebugPlot(targetPosition, currentPos, output, targetVelocity);
        }
    }

    private void sendDebugPlot(double targetDeg, double currentDeg, double power, double targetVelocity) {
        long time = System.currentTimeMillis();
        plotClient.sendLineY(time, targetDeg, 1);       // Left Y-Axis: Target position (deg)
        plotClient.sendLineY(time, currentDeg, 2);      // Left Y-Axis: Current position (deg)
        plotClient.sendLineY2(time, targetVelocity, 1);   // Right Y-Axis: Target velocity (deg/s)
        plotClient.sendLineY(time, tx, 3);

        plotClient.sendKeyValue(time, "Turret Target Deg", String.format(Locale.US, "%.1f", targetDeg));
        plotClient.sendKeyValue(time, "Turret Current Deg", String.format(Locale.US, "%.1f", currentDeg));
        plotClient.sendKeyValue(time, "Turret Servo Power", String.format(Locale.US, "%.3f", power));
        plotClient.sendKeyValue(time, "Target Velocity", String.format(Locale.US, "%.1f deg/s", targetVelocity));
        plotClient.sendKeyValue(time, "tx", String.format(Locale.US, "%.3f", tx));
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
        clusterTracker.startDetecting();
    }

    public void setAllianceToTrack(Alliance.Color alliance) {
        this.trackedAlliance = alliance;
        clusterTracker.setAllianceToTrack(alliance);
    }

    public Alliance.Color getAllianceToTrack() {
        return trackedAlliance;
    }

    public LimelightClusterTracker.ClusterPositionResult getLimelightClusterPosition() {
        return clusterTracker.getClusterPosition();
    }

    public LimelightClusterTracker.UpwardCluster getLimelightUpwardCluster() {
        return clusterTracker.getUpwardCluster();
    }

    public LimelightClusterTracker.DetectionResult getLimelightDetectionResult() {
        return clusterTracker.getDetectionResult();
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
        LimelightClusterTracker.ClusterPositionResult pos = clusterTracker.getClusterPosition();
        if (pos != null && pos.isValid()) {
            return true;
        }
        if (limelight == null || clusterTracker.isPaused()) return false;
        LLResult result = limelight.getLatestResult();
        return result != null && result.isValid();
    }

    // Position & manual power state (in degrees)
    public void setTargetPosition(double targetDeg) {
        this.controlMode = ControlMode.POSITION;
        this.targetPosition = clampPositionDeg(targetDeg);
        this.pidController.setSetPointPID(this.targetPosition);
        this.velocityTimer.reset();
        this.lastTargetPosition = this.targetPosition;
    }

    public double getTargetPosition() {
        return targetPosition;
    }

    public void holdPosition() {
        double currentPos = getTurretPosition();
        this.targetPosition = currentPos;
        this.controlMode = ControlMode.POSITION;
        this.manualPower = 0.0;
        this.pidController.setSetPointPID(this.targetPosition);
        this.velocityTimer.reset();
        this.lastTargetPosition = this.targetPosition;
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
        return pidController.hasPIDControllerReachedTarget();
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
        double currentPos = getTurretPosition();
        double targetDeg = currentPos + bearingDeg;
        setTargetPosition(targetDeg);
    }

    // Limit switch & encoder calibration
    public boolean isZeroSwitchPressed() {
        return zeroLimitSwitch != null && zeroLimitSwitch.isPressed();
    }

    public int getRawEncoderPosition() {
        return (turretEncoder != null) ? turretEncoder.getCurrentPosition() : 0;
    }

    /**
     * Gets the current turret position in angle degrees.
     */
    public double getTurretPosition() {
        if (turretEncoder != null) {
            int rawTicks = turretEncoder.getCurrentPosition() - encoderOffset;
            double deg = rawTicks / TICKS_PER_DEGREE;
            return isEncoderInverted ? -deg : deg;
        }
        return 0.0;
    }

    public double getTurretAngleDeg() {
        return getTurretPosition();
    }

    public void resetEncoders() {
        if (turretEncoder != null) {
            encoderOffset = turretEncoder.getCurrentPosition();
        }
        pidController.reset();
        velocityTimer.reset();
    }

    /**
     * Tells the turret which angle it is physically at right now, without moving it.
     * Use when the turret starts a match aimed somewhere other than straight ahead.
     * The control mode is unchanged, and the zero switch still re-zeroes the turret when it passes center.
     * @param angleDeg Angle relative to the robot's front: 0 = front, positive = right, negative = left.
     */
    public void setInitialPosition(double angleDeg) {
        double angle = clampPositionDeg(angleDeg);
        if (turretEncoder != null) {
            double encoderDeg = isEncoderInverted ? -angle : angle;
            encoderOffset = turretEncoder.getCurrentPosition() - (int) Math.round(encoderDeg * TICKS_PER_DEGREE);
        }
        targetPosition = angle;
        lastTargetPosition = angle;
        pidController.setSetPointPID(angle);
        pidController.reset();
        velocityTimer.reset();
    }

    public void setServoInverted(boolean inverted) {
        // servo inversion handled via encoder inversion or servo direction
        holdPosition();
        pidController.reset();
        velocityTimer.reset();
    }

    public void setEncoderInverted(boolean inverted) {
        this.isEncoderInverted = inverted;
    }

    public boolean isEncoderInverted() {
        return isEncoderInverted;
    }

    // PIDFV tuning methods
    public PIDFVController getPidController() {
        return pidController;
    }

    public void setPIDFVCoefficients(double kP, double kI, double kD, double kF, double kV) {
        pidController.setPIDFV(kP, kI, kD, kF, kV);
    }

    public void setKf(double kf) { pidController.setF(kf); }
    public void setKv(double kv) { pidController.setV(kv); }
    public void incrementP(double delta) { setPIDFVCoefficients(pidController.getKp() + delta, pidController.getKi(), pidController.getKd(), pidController.getKf(), pidController.getKv()); }
    public void incrementI(double delta) { setPIDFVCoefficients(pidController.getKp(), pidController.getKi() + delta, pidController.getKd(), pidController.getKf(), pidController.getKv()); }
    public void incrementD(double delta) { setPIDFVCoefficients(pidController.getKp(), pidController.getKi(), pidController.getKd() + delta, pidController.getKf(), pidController.getKv()); }
    public void incrementF(double delta) { incrementKf(delta); }
    public double getP() { return pidController.getKp(); }
    public double getI() { return pidController.getKi(); }
    public double getD() { return pidController.getKd(); }
    public double getKf() { return pidController.getKf(); }
    public double getKv() { return pidController.getKv(); }
    public void incrementKf(double delta) { setKf(getKf() + delta); }
    public void incrementKv(double delta) { setKv(getKv() + delta); }

    public double getFeedforwardDeadband() { return pidController.getDeadband(); }
    public void setFeedforwardDeadband(double deadband) { pidController.setDeadband(deadband); }
    public void incrementFeedforwardDeadband(double delta) { setFeedforwardDeadband(getFeedforwardDeadband() + delta); }

    public double getTolerance() { return tolerance; }
    public void setTolerance(double toleranceDeg) {
        tolerance = Math.max(0.0, toleranceDeg);
        pidController.setThresholdValuePID(tolerance / (MAX_ANGLE_DEG - MIN_ANGLE_DEG) * 100.0);
    }

    // Debugging (UDP plot client)
    public void setDebug(boolean enable) {
        if (enable && !this.isDebugEnabled) {
            this.isDebugEnabled = true;
            if (plotClient == null) {
                plotClient = new UdpClientPlot(plotClientHost, plotClientPort);
                if (plotClient.isInitialized()) {
                    long initTime = System.currentTimeMillis();
                    plotClient.sendYUnits(initTime, "Degrees");
                    plotClient.sendYLimits(initTime, 180.0, -180.0);
                    plotClient.sendYUnits2(initTime + 1, "Target Velocity (deg/s)");
                    plotClient.sendYLimits2(initTime + 1, 500.0, -500.0);

                    plotClient.sendSeriesNameLine(initTime + 2, "Turret Target Deg", 1);
                    plotClient.sendSeriesNameLine(initTime + 3, "Turret Current Deg", 2);
                    plotClient.sendSeriesNameLine2(initTime + 4, "Target Velocity", 1);

                    plotClient.sendTextMarker(initTime + 5, "Turret Subsystem Debug Enabled", "top");
                }
            }
        } else if (!enable && this.isDebugEnabled) {
            this.isDebugEnabled = false;
            closeDebug();
        }
    }

    public void setDebug(boolean enable, String host, int port) {
        this.plotClientHost = host;
        this.plotClientPort = port;
        setDebug(enable);
    }

    public boolean isDebugEnabled() {
        return isDebugEnabled;
    }

    public void closeDebug() {
        if (plotClient != null) {
            plotClient.close();
            plotClient = null;
        }
        this.isDebugEnabled = false;
    }

    // Software travel limit helpers (in degrees)
    private double clampPositionDeg(double positionDeg) {
        return Range.clip(positionDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
    }

    private double applySoftwareLimitPower(double currentDeg, double power) {
        if (currentDeg >= MAX_ANGLE_DEG && power > 0.0) {
            return 0.0;
        }
        if (currentDeg <= MIN_ANGLE_DEG && power < 0.0) {
            return 0.0;
        }
        return power;
    }

    // Telemetry
    public void addTelemetry(Telemetry telemetry) {
        double currentDeg = getTurretPosition();
        double targetDeg = targetPosition;
        double errorDeg = targetDeg - currentDeg;

        telemetry.addLine("\n=== TURRET SUBSYSTEM DIAGNOSTICS ===");
        telemetry.addData("Turret Control Mode", controlMode);
        telemetry.addData("Tracking Source", trackingSource);
        telemetry.addData("Turret Servo Status", turretServo != null ? "CONNECTED" : "NOT FOUND");
        telemetry.addData("Turret Encoder Status", turretEncoder != null ? "FOUND (" + turretEncoder.getDeviceName() + ")" : "NOT FOUND");
        telemetry.addData("Zero Limit Switch", zeroLimitSwitch != null ? (isZeroSwitchPressed() ? "PRESSED" : "RELEASED") : "NOT FOUND");

        telemetry.addLine("\n--- POSITION & TARGETING ---");
        telemetry.addData("Target Position", "%.1f deg (%d ticks)", targetDeg, (int)Math.round(targetDeg * TICKS_PER_DEGREE));
        telemetry.addData("Current Position", "%.1f deg (%d ticks)", currentDeg, (int)Math.round(currentDeg * TICKS_PER_DEGREE));
        telemetry.addData("Position Error", "%.1f deg", errorDeg);
        telemetry.addData("Target Reached", atTarget() ? "YES (within tolerance)" : "NO (moving)");

        telemetry.addData("Raw Encoder Value", getRawEncoderPosition());
        telemetry.addData("Encoder Zero Offset", encoderOffset);

        telemetry.addLine("\n--- PIDFV TUNING & DRIVE POWER ---");
        telemetry.addData("Servo Drive Power", "%.3f", turretServo != null ? turretServo.getPower() : 0.0);
        telemetry.addData("Commanded Manual Power", "%.3f", manualPower);
        telemetry.addData("PIDFV Coefficients", "P: %.5f | I: %.5f | D: %.5f | Kf: %.4f | Kv: %.4f",
                pidController.getKp(), pidController.getKi(), pidController.getKd(), pidController.getKf(), pidController.getKv());
        telemetry.addData("FF Deadband", "%.1f deg", pidController.getDeadband());
        telemetry.addData("Position Tolerance", "%.1f deg", tolerance);

        telemetry.addLine("\n=== VISION & LIMELIGHT LIVE FEED ===");
        telemetry.addData("Active Cluster Target", selectedCluster);
        telemetry.addData("Limelight Hardware", limelight != null ? "CONNECTED" : "NOT FOUND");

        LimelightClusterTracker.ClusterPositionResult pos = clusterTracker.getClusterPosition();
        telemetry.addData("Cluster Tracker Mode", clusterTracker.getMode());
        telemetry.addData("Tracked Alliance", clusterTracker.getTrackedAlliance());
        telemetry.addData("Cluster Valid", pos.isValid());
        telemetry.addData("Cluster TX", "%.2f deg", pos.getTx());
        telemetry.addData("Cluster Dist", "%.2f in", pos.getDistanceInches());
        telemetry.addData("Upward Cluster", clusterTracker.getUpwardCluster());
    }
}
