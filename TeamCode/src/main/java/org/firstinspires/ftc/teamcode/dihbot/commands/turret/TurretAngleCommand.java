package org.firstinspires.ftc.teamcode.dihbot.commands.turret;

import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.dihbot.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.utils.MathUtils;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

public class TurretAngleCommand extends CommandBase {
    private final TurretSubsystem turret;
    private final Supplier<Pose> robotPose;
    private final DoubleSupplier targetAngle;

    public TurretAngleCommand(TurretSubsystem turret, Supplier<Pose> robotPose, DoubleSupplier targetAngle){
        this.turret = turret;
        this.robotPose = robotPose;
        this.targetAngle = targetAngle;

        addRequirements(turret);
    }

    @Override
    public void execute() {
        double robotHeadingDeg = Math.toDegrees(robotPose.get().heading());
        turret.setAngle(MathUtils.normalize180(targetAngle.getAsDouble() + robotHeadingDeg));
    }
}
