package org.firstinspires.ftc.teamcode.Teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.Services.TurretService;
import org.firstinspires.ftc.teamcode.pedro.Constants;

//@Disabled
@TeleOp(name = "TurretRotationTuning")
public class TurretRotationTuning extends OpMode {

    private Follower follower;
    private final TurretService turretService = new TurretService();

    private final double initialX = 132.8;
    private final double initialY = 9.3;
    private final double initialTheta = Math.toRadians(90.0);

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(initialX, initialY, initialTheta));


        turretService.initTurret(
                hardwareMap.get(CRServo.class, "turretServo1"),
                hardwareMap.get(CRServo.class, "turretServo2"),
                hardwareMap.get(AnalogInput.class, "turretEncoder"),
                // Name of the motor port holding the A/B wires
                hardwareMap.get(DcMotorEx.class, "leftFront"),
                false
        );
    }

    @Override
    public void init_loop() {
        // Drive to forward (zero) while waiting for Start
        clearCache();
        turretService.setTargetAngle(0.0);
        turretService.updateTurret(0, false, false);
        showTelemetry();
    }

    @Override
    public void loop() {
        clearCache();
        follower.update();
        follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);

        Pose pose = follower.pose();

        /*
        double desired = turretService.getRotationAngle(pose.x(), pose.y(), pose.heading(), false);


        turretService.setTargetAngle(desired);
        turretService.updateTurret();

        showTelemetry();*/
    }

    // Makes sure encoder readings are fresh if bulk caching is set to manual
    private void clearCache() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.clearBulkCache();
        }
    }

    private void showTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("Robot X", pose.x());
        telemetry.addData("Robot Y", pose.y());
        telemetry.addData("Robot Heading Deg", Math.toDegrees(pose.heading()));
        telemetry.addData("Turret Target Deg", Math.toDegrees(turretService.getTargetAngle()));
        telemetry.addData("Turret Current Deg", Math.toDegrees(turretService.getCurrentAngle()));
        telemetry.addData("Turret Power", turretService.getPower());
        telemetry.addData("Encoder Raw Rad", turretService.getEncoderRad());
        telemetry.addData("Quad Counts", turretService.getQuadCounts());
        telemetry.addData("Encoder Fault", turretService.hasEncoderFault());
        telemetry.update();
    }

    @Override
    public void stop() {
        turretService.stopTurret();
    }
}