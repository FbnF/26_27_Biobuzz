package org.firstinspires.ftc.teamcode.Config;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Services.ShooterService;
import org.firstinspires.ftc.teamcode.Services.TurretService;
import org.firstinspires.ftc.teamcode.Services.extPIDF;

import java.util.function.DoublePredicate;

public class HardwareConfig {
    // Drive Motors
    public static final String LEFT_FRONT = "leftFront";
    public static final String RIGHT_FRONT = "rightFront";
    public static final String LEFT_BACK = "leftBack";
    public static final String RIGHT_BACK = "rightBack";

    // Subsystems
    public static final String LAUNCH_MOTOR = "launchMotor";
    public static final String LAUNCH_MOTOR_1 = "launchMotor1";
    public static final String INTAKE_MOTOR = "intakeMotor";
    public static final String TRANSFER_MOTOR = "transferMotor";
    public static final String GATE_SERVO = "gateServo";
    public static final String SIDE_SERVO_1 = "sideServo1";
    public static final String SIDE_SERVO_2 = "sideServo2";
    public static final String CONT_SERVO = "contServo";
    public static final String FLOWER_SERVO_1 = "flowerServo1";
    public static final String TURRET_SERVO_1 = "turretServo1";
    public static final String TURRET_SERVO_2 = "turretServo2";
    public static final String PUCK_LIGHT_1 = "puckLight1";
    public static final String PUCK_LIGHT_2 = "puckLight2";
    public static final String PUCK_LIGHT_3 = "puckLight3";
    public static final String TOUCH_SENSOR = "touchSensor";
    public static final String ANALOG_SENSOR = "turretEncoder";





   public static final double xdd = 20;
    //In miliseconds

}
