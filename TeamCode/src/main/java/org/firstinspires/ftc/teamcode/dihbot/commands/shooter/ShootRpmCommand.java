package org.firstinspires.ftc.teamcode.dihbot.commands.shooter;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.teamcode.dihbot.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.StopperSubsystem;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

public class ShootRpmCommand extends ParallelCommandGroup {
    private final StopperSubsystem stopper;
    private final IntakeSubsystem intake;

    public ShootRpmCommand(DoubleSupplier targetVelocity,
                           ShooterSubsystem shooter,
                           StopperSubsystem stopper, IntakeSubsystem intake,
                           Command... extra){
        this(targetVelocity, () -> true, shooter, stopper, intake, extra);
    }

    public ShootRpmCommand(DoubleSupplier targetVelocity,
                           BooleanSupplier canFeed,
                           ShooterSubsystem shooter,
                           StopperSubsystem stopper, IntakeSubsystem intake,
                           Command... extra){
        super(build(targetVelocity, canFeed, shooter, stopper, intake, extra));
        this.stopper = stopper;
        this.intake = intake;

        addRequirements(stopper, intake);
    }

    private static Command[] build(DoubleSupplier targetVelocity, BooleanSupplier canFeed,
                                   ShooterSubsystem shooter,
                                   StopperSubsystem stopper, IntakeSubsystem intake, Command[] extra) {
        Command[] all = new Command[2 + extra.length];
        all[0] = shooter.spinUp(targetVelocity);
        all[1] = new SequentialCommandGroup(
                new WaitUntilCommand(shooter::isReady),
                new InstantCommand(stopper::open),
                new WaitUntilCommand(stopper::isMoved),
                new RunCommand(() -> {
                    if (shooter.isReady() && canFeed.getAsBoolean()) intake.transfer();
                    else intake.stop();
                })
        );
        System.arraycopy(extra, 0, all, 2, extra.length);
        return all;
    }

    @Override
    public void end(boolean interrupted) {
        super.end(interrupted);
        intake.stop();
        stopper.close();
    }
}
