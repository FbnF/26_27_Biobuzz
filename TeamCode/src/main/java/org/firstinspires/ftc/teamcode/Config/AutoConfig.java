package org.firstinspires.ftc.teamcode.Config;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Services.ShooterService;
import org.firstinspires.ftc.teamcode.Services.TurretService;
import org.firstinspires.ftc.teamcode.Services.extPIDF;

@Config
public final class AutoConfig {
    Follower follower;
    Telemetry dashTelemetry;

    DcMotorEx launchMotor;
    DcMotorEx launchMotor1;

    DcMotorEx intakeMotor;
    DcMotorEx transferMotor;
    Servo gateServo;
    CRServo contServo;
    Servo flowerServo1;
    CRServo sideServo1;
    CRServo sideServo2;

    final extPIDF pidfext = new extPIDF();
    final PoseFactory p = PoseFactory.degrees();
    final TurretService turretService = new TurretService();
    final ShooterService shooterService = new ShooterService();





}
