package org.firstinspires.ftc.teamcode.Config;

import com.acmerobotics.dashboard.config.Config;

// Where each ball went in the last volley.
// These show up in FTC Dashboard as dropdowns under "ShotResults".
//
// After a volley in FlywheelShotTuner:
//   1. Pick UNDER, IN or OVER for each ball in Dashboard
//   2. Press A on gamepad 2 to send them
// The robot then changes the speed and clears these back to NOT_SET.
@Config
public class ShotResults {

    public enum Result { NOT_SET, UNDER, IN, OVER }

    public static Result BALL_1 = Result.NOT_SET;
    public static Result BALL_2 = Result.NOT_SET;
    public static Result BALL_3 = Result.NOT_SET;
    public static Result BALL_4 = Result.NOT_SET;
}
