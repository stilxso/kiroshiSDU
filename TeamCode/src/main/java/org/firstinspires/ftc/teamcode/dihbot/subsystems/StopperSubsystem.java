package org.firstinspires.ftc.teamcode.dihbot.subsystems;

import static org.firstinspires.ftc.teamcode.dihbot.consts.StopperConsts.*;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

public class StopperSubsystem extends SubsystemBase {
    private final ServoEx stopper;
    private boolean open = false;
    private double customPos = Double.NaN;
    private final ElapsedTime moveTimer = new ElapsedTime();

    public StopperSubsystem(ServoEx stopper){
        this.stopper = stopper;
    }

    @Override
    public void periodic() {
        super.periodic();
        stopper.set(getPos());
    }

    public void setPos(double pos) {
        moveTimer.reset();
        customPos = pos;
    }

    public void open(){
        moveTimer.reset();
        customPos = Double.NaN;
        open = true;
    }

    public void close(){
        moveTimer.reset();
        customPos = Double.NaN;
        open = false;
    }

    public double getPos() {
        if (!Double.isNaN(customPos)) return customPos;
        return open ? openPos : closedPos;
    }

    public boolean isOpen() {
        return open && Double.isNaN(customPos);
    }

    public boolean isMoved() {
        return moveTimer.milliseconds() > moveTimeMs;
    }
}
