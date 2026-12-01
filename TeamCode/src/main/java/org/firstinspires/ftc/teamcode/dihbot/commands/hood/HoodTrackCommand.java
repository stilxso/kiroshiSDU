package org.firstinspires.ftc.teamcode.dihbot.commands.hood;

import static org.firstinspires.ftc.teamcode.dihbot.consts.HoodConsts.kHoodPerRpm;
import static org.firstinspires.ftc.teamcode.dihbot.consts.HoodConsts.maxRpmComp;

import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.util.MathUtils;

import org.firstinspires.ftc.teamcode.dihbot.subsystems.HoodSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.ShooterSubsystem;

import java.util.function.DoubleSupplier;

public class HoodTrackCommand extends CommandBase {
    private final HoodSubsystem hood;
    private final ShooterSubsystem shooter;
    private final DoubleSupplier basePos;
    private double comp = 0;

    public HoodTrackCommand(HoodSubsystem hood, ShooterSubsystem shooter, DoubleSupplier basePos) {
        this.hood = hood;
        this.shooter = shooter;
        this.basePos = basePos;
        addRequirements(hood);
    }

    @Override
    public void execute() {
        comp = rpmComp(shooter);
        hood.setPos(basePos.getAsDouble() + comp);
    }

    public static double rpmComp(ShooterSubsystem shooter) {
        double target = shooter.getTargetRPM();
        if (target <= 0) return 0;
        return MathUtils.clamp(kHoodPerRpm * (shooter.getFilteredVel() - target), -maxRpmComp, maxRpmComp);
    }

    public double getComp() {
        return comp;
    }
}
