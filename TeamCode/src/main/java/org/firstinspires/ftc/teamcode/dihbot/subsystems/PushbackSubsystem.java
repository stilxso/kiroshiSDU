package org.firstinspires.ftc.teamcode.dihbot.subsystems;

import static org.firstinspires.ftc.teamcode.dihbot.consts.PbConsts.closedPos;
import static org.firstinspires.ftc.teamcode.dihbot.consts.PbConsts.openPos;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

public class PushbackSubsystem extends SubsystemBase {
    private final ServoEx pushback;
    private boolean open = false;
    private double customPos = Double.NaN;

    public PushbackSubsystem(ServoEx pushback){
        this.pushback = pushback;
    }

    @Override
    public void periodic() {
        super.periodic();
        pushback.set(getPushbackPos());
    }

    public void open(){
        customPos = Double.NaN;
        open = true;
    }

    public void close(){
        customPos = Double.NaN;
        open = false;
    }

    public void setPushbackPos(double pushbackPos) {
        customPos = pushbackPos;
    }

    public double getPushbackPos() {
        if (!Double.isNaN(customPos)) return customPos;
        return open ? openPos : closedPos;
    }
}
