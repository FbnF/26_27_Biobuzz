package org.firstinspires.ftc.teamcode.Services;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.utils.TinyCsvLoggerFlex;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

public class LoggingService {

    private static LoggingService instance = null;
    private TinyCsvLoggerFlex logger;
    private boolean enabled = true;
    private String teleopName = "unknown";

    public static synchronized LoggingService getInstance() {
        if (instance == null) {
            instance = new LoggingService();
        }
        return instance;
    }

    /**
     *
     * @param opMode
     * @param poseSupplier
     * @param currentTpsSupplier
     */
    public void init(OpMode opMode, Supplier<Pose> poseSupplier, DoubleSupplier currentTpsSupplier) {
        if (!enabled) return;

        stop();
        teleopName = resolveName(opMode);

        HardwareMap hardwareMap = opMode.hardwareMap;
        DcMotorEx launchMotor = getMotor(hardwareMap, "launchMotor");
        DcMotorEx launchMotor1 = getMotor(hardwareMap, "launchMotor1");
        DcMotorEx intakeMotor = getMotor(hardwareMap, "intakeMotor");


        Supplier<Pose> safePose = poseSupplier != null ? poseSupplier : () -> null;
        DoubleSupplier safeTps = currentTpsSupplier != null ? currentTpsSupplier : () -> Double.NaN;

        try {
            logger = TinyCsvLoggerFlex.create(
                    hardwareMap,
                    teleopName,
                    TinyCsvLoggerFlex.textCol("teleop", () -> teleopName),
                    TinyCsvLoggerFlex.doubleCol("current_tps", safeTps),
                    TinyCsvLoggerFlex.motorEx("launch", launchMotor),
                    TinyCsvLoggerFlex.motorEx("launch1", launchMotor1),
                    TinyCsvLoggerFlex.motorEx("intake", intakeMotor),
                    TinyCsvLoggerFlex.pedroPose("pose", safePose)
            );
        } catch (RuntimeException e) {
            logger = null;
        }
    }

    private static DcMotorEx getMotor(HardwareMap hardwareMap, String name) {
        try {
            return hardwareMap.get(DcMotorEx.class, name);
        } catch (Exception ignored) {
            return null;
        }
    }

    private static String resolveName(OpMode opMode) {
        if (opMode == null) return "unknown";
        TeleOp annotation = opMode.getClass().getAnnotation(TeleOp.class);
        if (annotation != null && !annotation.name().isEmpty()) return annotation.name();
        return opMode.getClass().getSimpleName();
    }

    public void record() {
        if (enabled && logger != null) {
            logger.record("run");
        }
    }

    public void stop() {
        if (logger != null) {
            logger.close();
            logger = null;
        }
    }

    public void setEnabled(boolean enabled) {
        this.enabled = enabled;
        if (!enabled) stop();
    }

    public boolean isEnabled() {
        return enabled;
    }

    public String getTeleopName() {
        return teleopName;
    }

    public String getLogFileName() {
        return logger != null ? logger.getFileName() : null;
    }
}
