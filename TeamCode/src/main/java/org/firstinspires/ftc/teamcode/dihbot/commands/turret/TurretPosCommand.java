package org.firstinspires.ftc.teamcode.dihbot.commands.turret;

import static org.firstinspires.ftc.teamcode.dihbot.consts.TurretConsts.*;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.dihbot.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.utils.MathUtils;

import java.util.function.Supplier;

public class TurretPosCommand extends CommandBase {
    protected final Supplier<Pose> targetPose;
    protected final TurretSubsystem turret;
    protected final Supplier<Pose> robotPose;
    protected final Supplier<Velocity> robotVel;
    public double fieldAngleTelemetry = 0;

    public TurretPosCommand(Supplier<Pose> targetPose, TurretSubsystem turret,
                            Supplier<Pose> robotPose, Supplier<Velocity> robotVel){
        this.targetPose = targetPose;
        this.turret = turret;
        this.robotPose = robotPose;
        this.robotVel = robotVel;

        addRequirements(this.turret);
    }

    @Override
    public void execute() {
        Pose robot = robotPose.get();
        Pose target = targetPose.get();
        Velocity vel = robotVel.get();

        double h = robot.heading();
        double turretX = robot.x() + offsetX * Math.cos(h) - offsetY * Math.sin(h);
        double turretY = robot.y() + offsetX * Math.sin(h) + offsetY * Math.cos(h);
        double dx = target.x() - turretX;
        double dy = target.y() - turretY;

        fieldAngleTelemetry = -Math.toDegrees(Math.atan2(dy, dx));
        double angle = Math.toDegrees(h) + fieldAngleTelemetry;

        double r2 = Math.max(dx * dx + dy * dy, 1);
        double turretVel = Math.toDegrees(vel.omega - (dy * vel.vx - dx * vel.vy) / r2);
        angle += turretVel * leadSec;

        turret.setAngle(MathUtils.normalize180(angle + correction()));
    }

    protected double correction(){
        return 0;
    }
}
