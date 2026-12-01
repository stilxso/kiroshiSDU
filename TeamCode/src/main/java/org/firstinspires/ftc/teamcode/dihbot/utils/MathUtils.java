package org.firstinspires.ftc.teamcode.dihbot.utils;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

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

    public static double swmTurretForVel(Velocity robotVelocity, Pose targetPose, Pose robotPose){
        Pose predictedPose = swmTarget(robotVelocity, targetPose);
        return -Math.toDegrees(Math.atan2(
                predictedPose.y() - robotPose.y(),
                predictedPose.x() - robotPose.x()
        ));
    }

    public static Pose swmTarget(Velocity robotVelocity, Pose targetPose){
        return getFutureTargetPos(targetPose, robotVelocity, getFlightTime());
    }

    private static double getFlightTime(){
        return 0;
    } //TODO shka

    private static Pose getFutureTargetPos(Pose targetPose, Velocity robotVelocity, double shotTime){
        return new Pose(targetPose.x() - (robotVelocity.vx * shotTime),
                targetPose.y() - (robotVelocity.vy * shotTime)
        );
    }
}
