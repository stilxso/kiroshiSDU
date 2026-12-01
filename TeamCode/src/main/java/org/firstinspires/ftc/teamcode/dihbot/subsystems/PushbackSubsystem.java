package org.firstinspires.ftc.teamcode.dihbot.subsystems;

import static org.firstinspires.ftc.teamcode.dihbot.consts.PbConsts.*;
import static org.firstinspires.ftc.teamcode.dihbot.consts.PbConsts.closedPos;
import static org.firstinspires.ftc.teamcode.dihbot.consts.PbConsts.openPos;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

public class PushbackSubsystem extends SubsystemBase {
    private ServoEx pushback;
    private double pushbackPos = closedPos;

    public PushbackSubsystem(ServoEx pushback){
        this.pushback = pushback;
    }

    @Override
    public void periodic() {
        super.periodic();
        pushback.set(pushbackPos);
    }

    public void open(){
        pushbackPos = openPos;
    }

    public void close(){
        pushbackPos = closedPos;
    }

    public void setPushbackPos(double pushbackPos) {
        this.pushbackPos = pushbackPos;
    }

    public double getPushbackPos() {
        return pushbackPos;
    }
}
