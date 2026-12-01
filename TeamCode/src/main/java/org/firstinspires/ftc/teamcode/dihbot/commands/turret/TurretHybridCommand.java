package org.firstinspires.ftc.teamcode.dihbot.commands.turret;

import static org.firstinspires.ftc.teamcode.dihbot.commands.turret.HybridAimConsts.*;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.dihbot.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.utils.Field.AprilTagClusters;
import org.firstinspires.ftc.teamcode.dihbot.utils.MathUtils;

import java.util.function.Supplier;

public class TurretHybridCommand extends TurretPosCommand {

    private final LimelightSubsystem ll;
    private final Supplier<AprilTagClusters.HiveState> cluster;
    private final ElapsedTime settledTimer = new ElapsedTime();

    private double offset = 0;
    private boolean seesTags = false;

    public TurretHybridCommand(Supplier<Pose> targetPose, TurretSubsystem turret, Supplier<Pose> robotPose,
                               Supplier<Velocity> robotVel, LimelightSubsystem ll,
                               Supplier<AprilTagClusters.HiveState> cluster){
        super(targetPose, turret, robotPose, robotVel);
        this.ll = ll;
        this.cluster = cluster;
    }

    @Override
    public void initialize() {
        if (!ll.isRunning()) ll.start();
    }

    @Override
    protected double correction() {
        if (!turret.isAtTarget()) settledTimer.reset();
        if (!ll.isNewFrame()) return offset;

        double tx = ll.getHiveTx(cluster.get());
        seesTags = !Double.isNaN(tx);

        if (seesTags && Math.abs(tx) > deadbandDeg && settledTimer.milliseconds() > ll.getFrameAgeMs()){
            offset = Math.max(-maxOffsetDeg, Math.min(maxOffsetDeg, offset + txGain * tx));
            settledTimer.reset();
        }
        return offset;
    }

    public boolean isAimed(){
        double dist = MathUtils.distance(robotPose.get(), targetPose.get());
        double err = Math.toRadians(Math.abs(turret.getTrackingErrorDeg()));
        return turret.isReachable() && dist * Math.sin(err) <= aimToleranceIn;
    }

    public void resetOffset(){
        offset = 0;
    }

    public double getOffset(){
        return offset;
    }

    public boolean seesTags(){
        return seesTags;
    }
}
