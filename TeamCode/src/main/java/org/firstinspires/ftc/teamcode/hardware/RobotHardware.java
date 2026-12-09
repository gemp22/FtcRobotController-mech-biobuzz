package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;

import org.firstinspires.ftc.teamcode.util.GoBildaPinpointDriver; // Assuming this is the correct package for GoBildaPinpointDriver

import java.util.List;

/**
 - This class centralizes the hardware mapping and configuration for the robot.
 - Its purpose is to:
 - 1.  Define all hardware configuration names in one place (as public static final strings).
 - 2.  Declare all hardware device objects.
 - 3.  Provide a single init() method that performs all hardwareMap.get() calls.
 *
 - This makes the robot's configuration easier to manage and decouples the subsystems
 - from the hardware mapping process.
 */
public class RobotHardware {

    // --- HARDWARE NAME CONSTANTS ---
    // These names must match the configuration on the Driver Station/Control Hub.

    // Drivetrain
    public static final String FRONT_LEFT_DRIVE_NAME = "front_left_drive";
    public static final String BACK_LEFT_DRIVE_NAME = "back_left_drive";
    public static final String FRONT_RIGHT_DRIVE_NAME = "front_right_drive";
    public static final String BACK_RIGHT_DRIVE_NAME = "back_right_drive";
    public static final String ODO_NAME = "odo";

    // Intake & Feeder
    public static final String INTAKE_MOTOR_1_NAME = "intake_roller_1";
    public static final String INTAKE_MOTOR_2_NAME = "intake_roller_2";
    public static final String INTAKE_SERVO_NAME = "intake_servo_1";
    public static final String INTAKE_CAMERA_NAME = "huskylens";

    public static final String BEAM_SENSOR_1_NAME = "beam1";
    public static final String BEAM_SENSOR_2_NAME = "beam2";
    public static final String BEAM_SENSOR_3_NAME = "beam3";
    public static final String BEAM_SENSOR_4_NAME = "beam4";
    public static final String BEAM_SENSOR_5_NAME = "beam5";
    public static final String BEAM_SENSOR_6_NAME = "beam6";

    // Shooter
    public static final String SHOOTER_MOTOR_1_NAME = "shooter_motor_1";
    public static final String SHOOTER_MOTOR_2_NAME = "shooter_motor_2";
    public static final String HOOD_SERVO_NAME = "hood_servo";

    // Lift
    public static final String FLOWER_SERVO_NAME = "lift_servo";
    public static final String FLOWER_LIMIT_SWITCH_NAME = "lift_limit_switch";

    // Turret
    public static final String TURRET_SERVO_NAME = "turret_servo";
    public static final String TURRET_TOUCH_SENSOR_NAME = "turret_touch";

    // Vision
    public static final String LIMELIGHT_NAME = "limelight";



    // --- HARDWARE DEVICE OBJECTS ---

    // Drivetrain
    public DcMotor frontLeftDrive;
    public DcMotorEx backLeftDrive;
    public DcMotorEx frontRightDrive;
    public DcMotorEx backRightDrive;
    public GoBildaPinpointDriver odo;

    // Intake & Feeder
    public DcMotorEx intakeMotor;
    public DcMotorEx feederMotor;
    public Servo intakeServo;
    public HuskyLens huskyLens;

    public DigitalChannel feederBeamOne;
    public DigitalChannel feederBeamTwo;
    public DigitalChannel beamSensorThree;
    public DigitalChannel beamSensorFour;
    public DigitalChannel beamSensorFive;
    public DigitalChannel beamSensorSix;

    // Shooter
    public DcMotorEx shooterMotor1;
    public DcMotorEx shooterMotor2;
    public Servo hoodServo;

    // Lift
    public CRServo liftServo;
    public DcMotorEx liftEncoder;
    public TouchSensor liftLimitSwitchBottom;
    public TouchSensor liftLimitSwitchTop;
    public TouchSensor liftLimitSwitch;

    // Turret
    public CRServo turretServo;
    public DcMotorEx turretEncoder;
    public TouchSensor turretTouchSensor;

    // Vision
    public Limelight3A limelight;
    public HuskyLens huskyLensVision;

    // Hubs
    public List<LynxModule> allHubs;

    /**
     - Initializes all hardware devices from the given HardwareMap.
     - This method should be called once in the init() of your OpMode.
     - @param hardwareMap The HardwareMap from the OpMode, used to map strings to devices.
     */
    public void init(HardwareMap hardwareMap) {
        // Drivetrain
        frontLeftDrive = hardwareMap.get(DcMotor.class, FRONT_LEFT_DRIVE_NAME);
        backLeftDrive = hardwareMap.get(DcMotorEx.class, BACK_LEFT_DRIVE_NAME);
        frontRightDrive = hardwareMap.get(DcMotorEx.class, FRONT_RIGHT_DRIVE_NAME);
        backRightDrive = hardwareMap.get(DcMotorEx.class, BACK_RIGHT_DRIVE_NAME);
        odo = hardwareMap.get(GoBildaPinpointDriver.class, ODO_NAME);

        // Intake & Feeder
        feederMotor = hardwareMap.get(DcMotorEx.class, INTAKE_MOTOR_1_NAME); // intake_roller_1
        intakeMotor = hardwareMap.get(DcMotorEx.class, INTAKE_MOTOR_2_NAME); // intake_roller_2

        intakeServo = hardwareMap.get(Servo.class, INTAKE_SERVO_NAME);

        huskyLens = hardwareMap.get(HuskyLens.class, INTAKE_CAMERA_NAME);

        try { feederBeamOne = hardwareMap.get(DigitalChannel.class, BEAM_SENSOR_1_NAME); } catch (Exception ignored) {}
        try { feederBeamTwo = hardwareMap.get(DigitalChannel.class, BEAM_SENSOR_2_NAME); } catch (Exception ignored) {}
        try { beamSensorThree = hardwareMap.get(DigitalChannel.class, BEAM_SENSOR_3_NAME);} catch (Exception ignored) {}
        try { beamSensorFour = hardwareMap.get(DigitalChannel.class, BEAM_SENSOR_4_NAME); } catch (Exception ignored) {}
        try { beamSensorFive = hardwareMap.get(DigitalChannel.class, BEAM_SENSOR_5_NAME); } catch (Exception ignored) {}
        try { beamSensorSix = hardwareMap.get(DigitalChannel.class, BEAM_SENSOR_6_NAME); } catch (Exception ignored) {}

        // Shooter
        shooterMotor1 = hardwareMap.get(DcMotorEx.class, SHOOTER_MOTOR_1_NAME);
        shooterMotor2 = hardwareMap.get(DcMotorEx.class, SHOOTER_MOTOR_2_NAME);
        hoodServo = hardwareMap.get(Servo.class, HOOD_SERVO_NAME);

        // Lift
        liftServo = hardwareMap.get(CRServo.class, FLOWER_SERVO_NAME);
        liftEncoder = backRightDrive;

        liftLimitSwitch = hardwareMap.get(TouchSensor.class, FLOWER_LIMIT_SWITCH_NAME);
        liftLimitSwitchBottom = liftLimitSwitch; // Only lift_limit_switch_bottom is used for the bottom limit
        liftLimitSwitchTop = null; // No top limit switch is used

        // Turret
        turretServo = hardwareMap.get(CRServo.class, TURRET_SERVO_NAME);
        turretEncoder = frontRightDrive;
        turretTouchSensor = hardwareMap.get(TouchSensor.class, TURRET_TOUCH_SENSOR_NAME);

        // Vision
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        huskyLensVision = huskyLens;

        // Hubs
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule module : allHubs) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }
}