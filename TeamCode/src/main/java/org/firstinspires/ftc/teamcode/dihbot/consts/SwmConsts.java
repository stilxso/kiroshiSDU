package org.firstinspires.ftc.teamcode.dihbot.consts;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class SwmConsts {
    public static double latencySec = 0.12;
    public static int medianWindow = 5;
    public static double accelTau = 0.08;
    public static double jerkTau = 0.05;
    public static double maxFireJerk = 1500;
    public static int solverIterations = 3;
}
