package org.firstinspires.ftc.teamcode.dihbot.commands;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;

import org.firstinspires.ftc.teamcode.dihbot.commands.hood.HoodTrackCommand;
import org.firstinspires.ftc.teamcode.dihbot.commands.shooter.ShootRpmCommand;
import org.firstinspires.ftc.teamcode.dihbot.commands.turret.TurretAngleCommand;
import org.firstinspires.ftc.teamcode.dihbot.robot.RobotContainer;
import org.firstinspires.ftc.teamcode.dihbot.utils.MathUtils;

import java.util.function.Supplier;

public class SWM extends ParallelCommandGroup {

    public SWM(Supplier<Pose> targetPose, Supplier<Pose> robotPose, Supplier<Velocity> robotVel,
               RobotContainer robot){
        super(
                new ShootRpmCommand(
                        () -> robot.shotRpm(robotPose.get(), MathUtils.swmTarget(robotVel.get(), targetPose.get())),
                        robot.getShooterSubsystem(), robot.getStopperSubsystem(), robot.getIntakeSubsystem(),
                        new HoodTrackCommand(robot.getHoodSubsystem(), robot.getShooterSubsystem(),
                                () -> robot.shotHoodPos(robotPose.get(), MathUtils.swmTarget(robotVel.get(), targetPose.get())))
                ),
                new TurretAngleCommand(robot.getTurretSubsystem(), robotPose,
                        () -> MathUtils.swmTurretForVel(robotVel.get(), targetPose.get(), robotPose.get()))
        );
    }
}
