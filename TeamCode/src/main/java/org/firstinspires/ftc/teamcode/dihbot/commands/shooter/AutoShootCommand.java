package org.firstinspires.ftc.teamcode.dihbot.commands.shooter;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.dihbot.commands.hood.HoodTrackCommand;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.HoodSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.StopperSubsystem;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

public class AutoShootCommand extends CommandBase {

    private final ShooterSubsystem shooter;
    private final StopperSubsystem stopper;
    private final IntakeSubsystem intake;
    private final HoodSubsystem hood;
    private final DoubleSupplier rpm;
    private final DoubleSupplier hoodPos;
    private final BooleanSupplier turretReady;
    private final double feedMs;

    private final ElapsedTime dt = new ElapsedTime();
    private boolean opened;
    private double fedMs;

    public AutoShootCommand(DoubleSupplier rpm, DoubleSupplier hoodPos, BooleanSupplier turretReady, double feedMs,
                            ShooterSubsystem shooter, StopperSubsystem stopper, IntakeSubsystem intake,
                            HoodSubsystem hood){
        this.rpm = rpm;
        this.hoodPos = hoodPos;
        this.turretReady = turretReady;
        this.feedMs = feedMs;
        this.shooter = shooter;
        this.stopper = stopper;
        this.intake = intake;
        this.hood = hood;
        addRequirements(shooter, stopper, intake, hood);
    }

    @Override
    public void initialize() {
        opened = false;
        fedMs = 0;
        dt.reset();
    }

    @Override
    public void execute() {
        double step = dt.milliseconds();
        dt.reset();

        shooter.setTargetRPM(rpm.getAsDouble());
        hood.setPos(hoodPos.getAsDouble() + HoodTrackCommand.rpmComp(shooter));
        boolean ready = shooter.isReady() && turretReady.getAsBoolean();

        if (!ready) {
            intake.stop();
            if (opened) {
                stopper.close();
                opened = false;
            }
            return;
        }

        if (!opened) {
            stopper.open();
            opened = true;
        }

        if (stopper.isMoved()) {
            intake.transfer();
            fedMs += step;
        } else {
            intake.stop();
        }
    }

    @Override
    public boolean isFinished() {
        return fedMs >= feedMs;
    }

    @Override
    public void end(boolean interrupted) {
        intake.stop();
        stopper.close();
    }

    public boolean isOpened(){
        return opened;
    }
}
