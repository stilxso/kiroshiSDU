package org.firstinspires.ftc.teamcode.dihbot.utils;

import com.pedropathing.math.Pose;

public class MathUtils {

    public static double normalize180(double angle){
        double normalized = angle % 360;
        if (normalized > 180) normalized -= 360;
        if (normalized <= -180) normalized += 360;

        return normalized;
    }
    public static double distance(Pose robot, Pose target){
        return Math.hypot(target.x() - robot.x(), target.y() - robot.y());
    }

    public static double getFlightTime(double distance){
        return 0;
    } //TODO shka
}
