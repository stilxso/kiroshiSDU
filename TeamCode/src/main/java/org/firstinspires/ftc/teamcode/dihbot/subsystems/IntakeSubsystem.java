package org.firstinspires.ftc.teamcode.dihbot.subsystems;

import static org.firstinspires.ftc.teamcode.dihbot.consts.IntakeConsts.transferPower;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class IntakeSubsystem extends SubsystemBase {

    private MotorEx intakeL, intakeR;
    private double powerR = 0;
    private double powerL = 0;
    private double current = 0;

    public IntakeSubsystem(MotorEx intakeL, MotorEx intakeR){
        this.intakeL = intakeL;
        this.intakeR = intakeR;
    }

    @Override
    public void periodic() {
        super.periodic();

        intakeL.set(powerL);
        intakeR.set(powerR);

        current = powerL != 0 ? intakeL.getCurrent(CurrentUnit.MILLIAMPS) : 0;
    }

    public void setPower(double power) {
        powerL = power;
        powerR = power;
    }

    public void stop(){
        powerL = 0;
        powerR = 0;
    }

    public void transfer(){
        powerL = transferPower;
        powerR = transferPower;
    }

    public void intake(){
        powerL = 1;
        powerR = 1;
    }

    public void outtake(){
        powerL = -1;
        powerR = -1;
    }

    public boolean isFull(){
        return current > 5400;
    }

    public double getCurrent(){
        return current;
    }
}
