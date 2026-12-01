package org.firstinspires.ftc.teamcode.dihbot.commands.turret;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class HybridAimConsts {
    public static double aimToleranceIn = 3;
    public static double txGain = 0.15;
    public static double deadbandDeg = 0.75;
    public static double maxOffsetDeg = 25;
}
