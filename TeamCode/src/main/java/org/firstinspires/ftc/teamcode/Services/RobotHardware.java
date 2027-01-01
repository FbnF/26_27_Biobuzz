package org.firstinspires.ftc.teamcode.Services;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import androidx.annotation.NonNull;

import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;

import org.firstinspires.ftc.teamcode.Config.HardwareConfig;
import org.firstinspires.ftc.teamcode.Config.NEWShooterConfig;
import org.firstinspires.ftc.teamcode.Config.Storage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

public class RobotHardware {
    private Follower follower;

    private Limelight3A limelight;

    private DcMotorEx launchMotor;
    private DcMotorEx launchMotor1;

    private DcMotor transferMotor;
    private DcMotor intakeMotor;

    //These are axon servos.
    private CRServo turretServo1;
    private CRServo turretServo2;

    private Servo gateServo;
    private Servo flowerServo1;

    private Servo puckLight1;
    private Servo puckLight2;
    private Servo puckLight3;
    private CRServo contServo;
    private CRServo sideServo1;
    private CRServo sideServo2;
    private TouchSensor touchSensor;
    private AnalogInput turretEncoder;

    private DcMotorEx encoderMotor;

    private final TurretService turretService = new TurretService();
    private static RobotHardware instance = null;
    public static RobotHardware getInstance() {
        if (instance == null) instance = new RobotHardware();
        return instance;
    }

    public void init(@NonNull extPIDF pidfext, HardwareMap hardwareMap) {
        follower = Constants.create(hardwareMap);

        follower.setPose(Storage.autoPose);
        launchMotor = hardwareMap.get(DcMotorEx.class, HardwareConfig.LAUNCH_MOTOR);
        launchMotor1 = hardwareMap.get(DcMotorEx.class, HardwareConfig.LAUNCH_MOTOR_1);
        transferMotor = hardwareMap.get(DcMotor.class, HardwareConfig.TRANSFER_MOTOR);
        intakeMotor = hardwareMap.get(DcMotor.class, HardwareConfig.INTAKE_MOTOR);
        turretServo1 = hardwareMap.get(CRServo.class, HardwareConfig.TURRET_SERVO_1);
        turretServo2 = hardwareMap.get(CRServo.class, HardwareConfig.TURRET_SERVO_2);
        contServo = hardwareMap.get(CRServo.class, HardwareConfig.CONT_SERVO);
        sideServo1 = hardwareMap.get(CRServo.class, HardwareConfig.SIDE_SERVO_1);
        sideServo2 = hardwareMap.get(CRServo.class, HardwareConfig.SIDE_SERVO_2);
        gateServo = hardwareMap.get(Servo.class, HardwareConfig.GATE_SERVO);
        flowerServo1 = hardwareMap.get(Servo.class, HardwareConfig.FLOWER_SERVO_1);
        puckLight1 = hardwareMap.get(Servo.class, HardwareConfig.PUCK_LIGHT_1);
        puckLight2 = hardwareMap.get(Servo.class, HardwareConfig.PUCK_LIGHT_2);
        puckLight3 = hardwareMap.get(Servo.class, HardwareConfig.PUCK_LIGHT_3);
        encoderMotor = hardwareMap.get(DcMotorEx.class, HardwareConfig.LEFT_FRONT);
        turretEncoder = hardwareMap.get(AnalogInput.class, HardwareConfig.ANALOG_SENSOR);
        touchSensor = hardwareMap.get(TouchSensor.class, HardwareConfig.TOUCH_SENSOR);


        turretService.initTurret(
                turretServo1,
                turretServo2,
                turretEncoder,
                encoderMotor,
                false
        );
        launchMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        launchMotor1.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        launchMotor.setDirection(DcMotorEx.Direction.FORWARD);
        launchMotor1.setDirection(DcMotorEx.Direction.REVERSE);
        launchMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        launchMotor1.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setDirection(DcMotor.Direction.FORWARD);
        transferMotor.setDirection(DcMotor.Direction.FORWARD);
        sideServo2.setDirection(CRServo.Direction.REVERSE);
        flowerServo1.setDirection(Servo.Direction.FORWARD);
        gateServo.setDirection(Servo.Direction.FORWARD);
        gateServo.setPosition(0.0);
        pidfext.reset();
        //Resetting powers:
        launchMotor.setPower(0.0);
        launchMotor1.setPower(0.0);
        intakeMotor.setPower(0.0);
        transferMotor.setPower(0.0);
        sideServo1.setPower(0.0);
        sideServo2.setPower(0.0);
        gateServo.setPosition(NEWShooterConfig.CloseGate);
        flowerServo1.setPosition(0.5);

        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }


    }
    public void initAuto(@NonNull extPIDF pidfext, HardwareMap hardwareMap) {
        launchMotor = hardwareMap.get(DcMotorEx.class, HardwareConfig.LAUNCH_MOTOR);
        launchMotor1 = hardwareMap.get(DcMotorEx.class, HardwareConfig.LAUNCH_MOTOR_1);
        transferMotor = hardwareMap.get(DcMotor.class, HardwareConfig.TRANSFER_MOTOR);
        intakeMotor = hardwareMap.get(DcMotor.class, HardwareConfig.INTAKE_MOTOR);
        turretServo1 = hardwareMap.get(CRServo.class, HardwareConfig.TURRET_SERVO_1);
        turretServo2 = hardwareMap.get(CRServo.class, HardwareConfig.TURRET_SERVO_2);
        contServo = hardwareMap.get(CRServo.class, HardwareConfig.CONT_SERVO);
        sideServo1 = hardwareMap.get(CRServo.class, HardwareConfig.SIDE_SERVO_1);
        sideServo2 = hardwareMap.get(CRServo.class, HardwareConfig.SIDE_SERVO_2);
        gateServo = hardwareMap.get(Servo.class, HardwareConfig.GATE_SERVO);
        flowerServo1 = hardwareMap.get(Servo.class, HardwareConfig.FLOWER_SERVO_1);
        encoderMotor = hardwareMap.get(DcMotorEx.class, HardwareConfig.LEFT_FRONT);
        turretEncoder = hardwareMap.get(AnalogInput.class, HardwareConfig.ANALOG_SENSOR);
        touchSensor = hardwareMap.get(TouchSensor.class, HardwareConfig.TOUCH_SENSOR);


        turretService.initTurret(
                turretServo1,
                turretServo2,
                turretEncoder,
                encoderMotor,
                false
        );
        launchMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        launchMotor1.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        launchMotor.setDirection(DcMotorEx.Direction.FORWARD);
        launchMotor1.setDirection(DcMotorEx.Direction.REVERSE);
        launchMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        launchMotor1.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setDirection(DcMotor.Direction.FORWARD);
        transferMotor.setDirection(DcMotor.Direction.FORWARD);
        sideServo2.setDirection(CRServo.Direction.REVERSE);
        flowerServo1.setDirection(Servo.Direction.FORWARD);
        gateServo.setDirection(Servo.Direction.FORWARD);
        gateServo.setPosition(0.1);
        pidfext.reset();
        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }


    }

    // ---------------- Getters ----------------

    public DcMotorEx getLaunchMotor() { return launchMotor; }
    public DcMotorEx getLaunchMotor1() { return launchMotor1; }
    public DcMotor getIntakeMotor() { return intakeMotor; }
    public DcMotor getTransferMotor() { return transferMotor; }
    public Servo getGateServo() { return gateServo; }
    public Servo getFlowerServo1() { return flowerServo1; }
    public CRServo getContServo() { return contServo; }
    public CRServo getSideServo1() { return sideServo1; }
    public CRServo getSideServo2() { return sideServo2; }
    public TurretService getTurretService() { return turretService; }
}