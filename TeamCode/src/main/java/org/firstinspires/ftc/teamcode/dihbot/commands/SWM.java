package org.firstinspires.ftc.teamcode.dihbot.commands;

import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;

import org.firstinspires.ftc.teamcode.dihbot.commands.hood.HoodTrackCommand;
import org.firstinspires.ftc.teamcode.dihbot.commands.shooter.ShootRpmCommand;
import org.firstinspires.ftc.teamcode.dihbot.commands.turret.TurretPosCommand;
import org.firstinspires.ftc.teamcode.dihbot.robot.RobotContainer;
import org.firstinspires.ftc.teamcode.dihbot.utils.RobotMotion;

import java.util.function.Supplier;

public class SWM extends ParallelCommandGroup {

    public SWM(Supplier<Pose> target, RobotContainer robot){
        this(target, robot, robot.getMotion());
    }

    private SWM(Supplier<Pose> target, RobotContainer robot, RobotMotion motion){
        super(
                new ShootRpmCommand(
                        () -> robot.shotRpm(motion.releasePose(), motion.virtualTarget(target.get())),
                        motion::isSteady,
                        robot.getShooterSubsystem(), robot.getStopperSubsystem(), robot.getIntakeSubsystem(),
                        new HoodTrackCommand(robot.getHoodSubsystem(), robot.getShooterSubsystem(),
                                () -> robot.shotHoodPos(motion.releasePose(), motion.virtualTarget(target.get())))
                ),
                new TurretPosCommand(
                        () -> motion.virtualTarget(target.get()),
                        robot.getTurretSubsystem(),
                        motion::releasePose,
                        motion::releaseVelocity)
        );
    }
}
