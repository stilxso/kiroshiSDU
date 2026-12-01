package org.firstinspires.ftc.teamcode.dihbot.consts;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class ShooterConsts {
    public static double kP = 0;
    public static double kV = 0;
    public static double kS = 0;
    public static double fullPowerGate = 0.03;
    public static double tolerance = 50;
    public static double readyDebounceMs = 50;
    public static double kalmanQ = 1e8;
    public static double kalmanR = 400;
    public static double encoderFaultPower = 0.5;
    public static double encoderFaultRpm = 100;
    public static double encoderFaultMs = 300;

    public static double[] dx = {0, 1,2};
    public static double[] dy = {0, 1,2};
    public static double[][] rpm = {
            {3000, 3100, 2900},
            {3000, 3100, 2900},
            {3000, 3100, 2900}
    };

}
