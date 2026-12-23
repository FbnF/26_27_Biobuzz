package org.firstinspires.ftc.teamcode.Services;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

// Status light logic
public class LedService {

    private static LedService instance = null;
    
    // LED positions
    private static final double SEARCHING = 0.287; 
    private static final double BLOCKED = 0.368;   
    private static final double READY = 0.622;
    private static final double SHOOTING = 0.722;

    private static final double WHITE = 1.0;
    private static final double OFF = 0.0;

    private ElapsedTime flashTimer = new ElapsedTime();
    private boolean isWarning = false;
    private int flashCount = 0;
    private boolean flashState = false;

    public static LedService getInstance() {
        if (instance == null) instance = new LedService();
        return instance;
    }

    public void atVelocityIndicator(boolean flywheelActive, boolean atSpeed, Servo puckLight) {
        if (isWarning) return;
        if (puckLight == null) return;

        if (!flywheelActive) {
            puckLight.setPosition(SEARCHING);
        } else if (!atSpeed) {
            puckLight.setPosition(BLOCKED);
        } else {
            puckLight.setPosition(READY);
        }
    }
    public void gateIsOpenIndicator(boolean gateOpen,Servo puckLight) {
        if (isWarning) return;
        if (puckLight == null) return;

        if (!gateOpen) {
            puckLight.setPosition(OFF);
        } else {
            puckLight.setPosition(SHOOTING);
        }
    }
    public void pollenIndicator(boolean fourPollen,Servo puckLight) {
        if (isWarning) return;
        if (puckLight == null) return;

        if (!fourPollen) {
            puckLight.setPosition(OFF);
        } else {
            puckLight.setPosition(WHITE);
        }
    }

    public void triggerWarning() {
        if (!isWarning) {
            isWarning = true;
            flashCount = 0;
            flashTimer.reset();
        }
    }

    public void update(Servo puckLight) {
        if (!isWarning) return;
        if (flashTimer.milliseconds() > 200) {
            flashState = !flashState;
            puckLight.setPosition(flashState ? BLOCKED : OFF);
            flashTimer.reset();
            if (!flashState) flashCount++;
            if (flashCount >= 5) isWarning = false;
        }
    }

    public void runLEDS(Servo puckLight1,Servo puckLight2,Servo puckLight3,boolean flywheelActive, boolean atSpeed, boolean gateOpen, boolean fourPollen ){
        atVelocityIndicator(flywheelActive,atSpeed,puckLight1);
        gateIsOpenIndicator(gateOpen,puckLight2);
        pollenIndicator(fourPollen, puckLight3);
        update(puckLight1);
        update(puckLight2);
        update(puckLight3);

    }




}
