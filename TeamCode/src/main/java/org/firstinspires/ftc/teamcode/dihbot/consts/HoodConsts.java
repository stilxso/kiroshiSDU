package org.firstinspires.ftc.teamcode.dihbot.consts;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class HoodConsts {
    public static double minPos = 0;
    public static double maxPos = 1;
    public static double restPos = 0;
    public static double kHoodPerRpm = 0;
    public static double maxRpmComp = 0.1;

    public static double[][] pos = {
            {0.5, 0.5, 0.5},
            {0.5, 0.5, 0.5},
            {0.5, 0.5, 0.5}
    };
}
