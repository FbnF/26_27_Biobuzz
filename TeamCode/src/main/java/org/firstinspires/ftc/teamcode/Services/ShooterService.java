package org.firstinspires.ftc.teamcode.Services;


import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Config.NEWShooterConfig;
//import org.firstinspires.ftc.teamcode.utils.Calculations;


// Ballistics math
public class ShooterService {

    private static ShooterService instance = null;
    private boolean isBlue = false;
    private double lastTargetTPS = 0.0;
    private static final double MAX_ALLOWED_TPS = 1690.0;

    // Telemetry fields
    private double physicsTPS = 0.0;
    private double tableTPS = 0.0;
    private double baseTPS = 0.0;
    private double finalTPS = 0.0;

    public static ShooterService getInstance() {
        if (instance == null) instance = new ShooterService();
        return instance;
    }

    public void setIsBlue(boolean blue) { this.isBlue = blue; }

    public double calculateInterprolateValue(double distanceInches, double[]distTable, double[] tpsTable, double max) {
        if (distanceInches < NEWShooterConfig.MIN_RANGE_IN) {
            physicsTPS = tableTPS = baseTPS = finalTPS = 0.0;
            return lastTargetTPS * 0.8;
        }


        tableTPS = interpolate(distanceInches, distTable, tpsTable);
       // double scaled = NEWShooterConfig.USE_TABLE ? tableTPS : (tableTPS * NEWShooterConfig.TPS_SCALE + NEWShooterConfig.TPS_OFFSET);

        finalTPS = Math.min(tableTPS, max);
        finalTPS = Math.min(finalTPS, NEWShooterConfig.TPS_MAX_AUTO);

        lastTargetTPS = finalTPS;
        return finalTPS;
    }

    private double interpolate(double x, double[] xTable, double[] yTable) {
        if (xTable == null || yTable == null || xTable.length < 2) return 0.0;
        if (x <= xTable[0]) return yTable[0];
        int last = xTable.length - 1;
        if (x >= xTable[last]) return yTable[last];

        int i = 0;
        while (i < last - 1 && x > xTable[i + 1]) i++;

        double x0 = xTable[i];
        double x1 = xTable[i + 1];
        double y0 = yTable[i];
        double y1 = yTable[i + 1];

        return y0 + (x - x0) * (y1 - y0) / (x1 - x0);
    }
    private double distance(double X, double Y, double targetX, double targetY){
        return Math.sqrt(Math.pow((targetX-X), 2)+ Math.pow((targetY-Y), 2));

    }
    public void runShooterLogic(boolean isBlue, boolean isShooting, DcMotorEx launchMotor, DcMotorEx launchMotor1, DcMotor intakeMotor, DcMotor transferMotor, CRServo contServo, Servo gateServo, double X, double Y, ElapsedTime shootTimer, extPIDF pidfext, double endTime){
        double intakePower;
        double contServoPower;
        double transferPower;
        double activeTPS;
        double curDistance;
        gateServo.setPosition(NEWShooterConfig.openGate);
        if (isBlue){
            curDistance = distance(X, Y, NEWShooterConfig.blueTargetX, NEWShooterConfig.blueTargetY);
        }
        else if (!isBlue && Y > 70){
            curDistance = distance(X, Y, NEWShooterConfig.redTargetX, NEWShooterConfig.redAUTargetY);
        }
        else {
            curDistance = distance(X, Y, NEWShooterConfig.redAUTargetX, NEWShooterConfig.redAUTargetY);
        }
        shootTimer.reset();
        while (isShooting) {
            activeTPS = ShooterService.getInstance().calculateInterprolateValue(
                    curDistance,
                    NEWShooterConfig.DIST_IN_GROUP,
                    NEWShooterConfig.TPS_AT_DIST_GROUP,
                    2800);
            intakePower = ShooterService.getInstance().calculateInterprolateValue(
                    curDistance,
                    NEWShooterConfig.DIST_IN_GROUP,
                    NEWShooterConfig.IntakePower,
                    1.0);
            contServoPower = ShooterService.getInstance().calculateInterprolateValue(
                    curDistance,
                    NEWShooterConfig.DIST_IN_GROUP,
                    NEWShooterConfig.CNTServo,
                    1.0);
            if (shootTimer.milliseconds() >= endTime*100) {
                transferPower = 0.8;
                contServoPower = 0.0;
                gateServo.setPosition(NEWShooterConfig.CloseGate);
                activeTPS = 0;
                isShooting = false;
            } else if (shootTimer.milliseconds() >= NEWShooterConfig.fourthTiming) {
                transferPower = ShooterService.getInstance().calculateInterprolateValue(
                        curDistance,
                        NEWShooterConfig.DIST_IN_GROUP,
                        NEWShooterConfig.FourthTransferPower,
                        1.0);
            } else {
                transferPower = ShooterService.getInstance().calculateInterprolateValue(
                        curDistance,
                        NEWShooterConfig.DIST_IN_GROUP,
                        NEWShooterConfig.TransferPower,
                        1.0);
            }
            intakeMotor.setPower(intakePower);
            contServo.setPower(contServoPower);
            transferMotor.setPower(transferPower);
            double appliedPower = (activeTPS > 0) ? pidfext.loopPIDF(launchMotor, activeTPS, launchMotor.getVelocity() , NEWShooterConfig.kP, NEWShooterConfig.kI, NEWShooterConfig.kD, NEWShooterConfig.kF) : 0.0;
            launchMotor.setPower(appliedPower);
            launchMotor1.setPower(appliedPower);
        }













    }














    public void reset() { lastTargetTPS = 0.0; }

    public double getPhysicsTPS() { return physicsTPS; }
    public double getTableTPS() { return tableTPS; }
    public double getBaseTPS() { return baseTPS; }
    public double getFinalTPS() { return finalTPS; }
}
