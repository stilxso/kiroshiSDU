package org.firstinspires.ftc.teamcode.dihbot.subsystems;

import static org.firstinspires.ftc.teamcode.dihbot.consts.HoodConsts.*;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;
import com.seattlesolvers.solverslib.util.MathUtils;

import org.firstinspires.ftc.teamcode.dihbot.utils.DriverTelemetry;

import java.util.function.DoubleSupplier;

public class HoodSubsystem extends SubsystemBase {
    private final ServoEx hood;
    private double pos = restPos;

    public HoodSubsystem(ServoEx hood) {
        this.hood = hood;
        setDefaultCommand(new RunCommand(this::rest, this));
    }

    @Override
    public void periodic() {
        super.periodic();
        hood.set(pos);
    }

    public void setPos(double pos) {
        this.pos = MathUtils.clamp(pos, minPos, maxPos);
    }

    public void rest() {
        setPos(restPos);
    }

    public Command track(DoubleSupplier pos) {
        return new RunCommand(() -> setPos(pos.getAsDouble()), this);
    }

    public double getPos() {
        return pos;
    }

    public void telemetry(DriverTelemetry tel) {
        tel.header("hood");
        tel.add("hood pos", pos);
    }
}
