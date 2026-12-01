package org.firstinspires.ftc.teamcode.dihbot.subsystems;

import static org.firstinspires.ftc.teamcode.dihbot.consts.StopperConsts.*;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;
import com.seattlesolvers.solverslib.util.Timing;

import java.util.concurrent.TimeUnit;

public class StopperSubsystem extends SubsystemBase {
    private final ServoEx stopper;
    private double pos = closedPos;
    private boolean isMoved = false;
    private Timing.Stopwatch timer;

    public StopperSubsystem(ServoEx stopper){
        this.stopper = stopper;
        timer = new Timing.Stopwatch(TimeUnit.MILLISECONDS);
    }

    @Override
    public void periodic() {
        super.periodic();
        stopper.set(pos);
        if (timer.elapsedTime() > moveTimeMs){
            isMoved = true;
        }
    }

    public void setPos(double pos) {
        timer.start();
        isMoved = false;
        this.pos = pos;
    }

    public void open(){
        timer.start();
        isMoved = false;
        pos = openPos;
    }

    public void close(){
        timer.start();
        isMoved = false;
        pos = closedPos;
    }

    public boolean isMoved() {
        return isMoved;
    }
}
