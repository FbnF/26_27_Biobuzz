package org.firstinspires.ftc.teamcode.Teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.Services.EKalmanFilterAI;
import org.firstinspires.ftc.teamcode.Services.TurretService;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "TurretRotationTuning")
public class TurretRotationTuning extends OpMode {

    private Follower follower;
    private AnalogInput turretEncoder;
    private DcMotorEx encoderMotor;
    private CRServo turretServo1;
    private CRServo turretServo2;
    private GoBildaPinpointDriver pinpoint;

    private final TurretService turretService = new TurretService();

    private int deltaT;

    private final double initialX = 132.8;
    private final double initialY = 9.3;
    private final double initialTheta = Math.toRadians(90.0);

    private double prevX = initialX;
    private double prevY = initialY;
    private double prevTheta = initialTheta;

    private final EKalmanFilterAI ekf = new EKalmanFilterAI(initialX, initialY, initialTheta);

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        follower.setPose(new Pose(initialX, initialY, initialTheta));

        turretServo1 = hardwareMap.get(CRServo.class, "turretServo1");
        turretServo2 = hardwareMap.get(CRServo.class, "turretServo2");
        turretEncoder = hardwareMap.get(AnalogInput.class, "turretEncoder");
        encoderMotor = hardwareMap.get(DcMotorEx.class, "encoderMotor");

        turretService.initTurret(turretServo1, turretServo2, turretEncoder, encoderMotor);
    }

    @Override
    public void loop() {
        follower.update();

        double forward = -gamepad1.left_stick_y;
        double lateral = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;
        follower.manual(forward, lateral, turn);

        Pose pose = follower.pose();
        double desiredAngle = turretService.getRotationAngle(
                pose.x(),
                pose.y(),
                pose.heading(),
                false
        );
        turretService.setTargetAngle(desiredAngle);
        turretService.updateTurret();

        double dx = pose.x() - prevX;
        double dy = pose.y() - prevY;

        double currentTheta = pose.heading();
        double deltaTheta = currentTheta - prevTheta;
        while (deltaTheta > Math.PI) deltaTheta -= 2.0 * Math.PI;
        while (deltaTheta < -Math.PI) deltaTheta += 2.0 * Math.PI;

        double avgTheta = prevTheta + (deltaTheta / 2.0);
        double deltaDist = dx * Math.cos(avgTheta) + dy * Math.sin(avgTheta);

        prevX = pose.x();
        prevY = pose.y();
        prevTheta = currentTheta;

        double[] fusedPose = ekf.update(deltaDist, deltaTheta, false, 0.0, 0.0, 0.0);

        deltaT++;

        telemetry.addData("Elapsed Time in Ms", deltaT * 20);
        telemetry.addData("Encoder Volts", turretService.getEncoderVoltage());
        telemetry.addData("Turret Target Deg", Math.toDegrees(turretService.getTargetAngle()));
        telemetry.addData("Turret Current Deg", Math.toDegrees(turretService.getCurrentAngle()));
        telemetry.addData("Kalman X", fusedPose[0]);
        telemetry.addData("Kalman Y", fusedPose[1]);
        telemetry.addData("Kalman theta", fusedPose[2]);
        telemetry.update();
    }

    @Override
    public void stop() {
        turretService.stopTurret();
    }
}