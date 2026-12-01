package org.firstinspires.ftc.teamcode.dihbot.commands.shooter;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.dihbot.commands.hood.HoodTrackCommand;
import org.firstinspires.ftc.teamcode.dihbot.robot.RobotContainer;

import java.util.function.Supplier;

public class ShootPoseCommand extends ShootRpmCommand {
    public ShootPoseCommand(Supplier<Pose> robotPose, Supplier<Pose> targetPose, RobotContainer robot){
        super(
                () -> robot.shotRpm(robotPose.get(), targetPose.get()),
                robot.getShooterSubsystem(), robot.getStopperSubsystem(), robot.getIntakeSubsystem(),
                new HoodTrackCommand(robot.getHoodSubsystem(), robot.getShooterSubsystem(),
                        () -> robot.shotHoodPos(robotPose.get(), targetPose.get()))
        );
    }
}
