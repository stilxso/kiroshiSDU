package org.firstinspires.ftc.teamcode.dihbot.subsystems;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.util.MathUtils;

import org.firstinspires.ftc.teamcode.dihbot.MasterController;
import org.firstinspires.ftc.teamcode.dihbot.hardware.CachingEncoder;
import org.firstinspires.ftc.teamcode.dihbot.hardware.CachingVoltageSensor;
import org.firstinspires.ftc.teamcode.dihbot.utils.DriverTelemetry;
import static org.firstinspires.ftc.teamcode.dihbot.consts.ShooterConsts.*;

import java.util.function.DoubleSupplier;

public class ShooterSubsystem extends SubsystemBase {

    private MotorEx shooterL;
    private MotorEx shooterR;
    private CachingEncoder cachingShooterEncoder;
    private CachingVoltageSensor cachingVoltageSensor;
    private final ElapsedTime readyTimer = new ElapsedTime();
    private double targetRPM = 0;
    private double curVel = 0;
    private double filteredVel = 0;
    private final ElapsedTime dtTimer = new ElapsedTime();
    private final ElapsedTime faultTimer = new ElapsedTime();
    private boolean encoderFault = false;
    private double openLoopPower = Double.NaN;
    private double power =0;
    private boolean ready = false;


    public ShooterSubsystem(MotorEx shooterR, MotorEx shooterL, CachingEncoder cachingShooterEncoder,
                            CachingVoltageSensor cachingVoltageSensor){
        this.shooterL = shooterL;
        this.shooterR = shooterR;
        this.cachingShooterEncoder = cachingShooterEncoder;
        this.cachingVoltageSensor = cachingVoltageSensor;

        setDefaultCommand(new RunCommand(() -> targetRPM = 0, this));
    }

    @Override
    public void periodic() {
        super.periodic();

        curVel = cachingShooterEncoder.getVelocity() * 60 / shooterL.getCPR();

        double dt = Math.min(dtTimer.seconds(), 0.1);
        dtTimer.reset();
        double alpha = velocityTau > 0 ? 1 - Math.exp(-dt / velocityTau) : 1;
        filteredVel += alpha * (curVel - filteredVel);

        double error = targetRPM - filteredVel;

        if (!Double.isNaN(openLoopPower)) {
            power = openLoopPower;
            faultTimer.reset();
        } else if (targetRPM <= 0) {
            power = 0;
            encoderFault = false;
            faultTimer.reset();
        } else {
            double ff = kS + kV * targetRPM;
            if (encoderFault) {
                power = ff;
            } else if (error > targetRPM * fullPowerGate) {
                power = 1;
            } else {
                power = MathUtils.clamp(ff + kP * error, 0, 1);
            }

            boolean noResponse = power >= encoderFaultPower && filteredVel < encoderFaultRpm;
            if (!noResponse) faultTimer.reset();
            if (faultTimer.milliseconds() > encoderFaultMs) encoderFault = true;
        }

        power = power * 13 / cachingVoltageSensor.getVoltage();

        shooterR.set(power);
        shooterL.set(power);

        boolean inTolerance = targetRPM > 0 && Math.abs(error) < tolerance;
        if (!inTolerance) readyTimer.reset();
        ready = inTolerance && readyTimer.milliseconds() >= readyDebounceMs;

    }

    public Command spinUp(DoubleSupplier targetRPM){
        return new RunCommand(() -> this.targetRPM = targetRPM.getAsDouble(), this);
    }

    public Command stop(){
        return new InstantCommand(() -> targetRPM = 0);
    }

    public void setTargetRPM(double targetRPM) {
        this.targetRPM = targetRPM;
    }

    public double getCurVel() {
        return curVel;
    }

    public void setOpenLoopPower(double power) {
        openLoopPower = MathUtils.clamp(power, 0, 1);
    }

    public void clearOpenLoop() {
        openLoopPower = Double.NaN;
    }

    public boolean isOpenLoop() {
        return !Double.isNaN(openLoopPower);
    }

    public double getFilteredVel() {
        return filteredVel;
    }

    public boolean isReady(){
        return ready;
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public double getPower() {
        return power;
    }

    public void telemetry(DriverTelemetry tel){
        tel.header("shooter");
        tel.add("target rpm", targetRPM);
        tel.add("rpm", curVel);
        tel.add("filtered rpm", filteredVel);
        tel.add("error", targetRPM - curVel);
        tel.add("power", power);
        tel.status("ready", ready);
        tel.status("encoder ok", !encoderFault);
    }

}
