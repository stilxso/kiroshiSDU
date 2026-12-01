package org.firstinspires.ftc.teamcode.dihbot.subsystems;

import static org.firstinspires.ftc.teamcode.dihbot.consts.ShooterConsts.*;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.util.MathUtils;

import org.firstinspires.ftc.teamcode.dihbot.hardware.CachingEncoder;
import org.firstinspires.ftc.teamcode.dihbot.hardware.CachingVoltageSensor;
import org.firstinspires.ftc.teamcode.dihbot.utils.DriverTelemetry;
import org.firstinspires.ftc.teamcode.dihbot.utils.KalmanVelocity;

import java.util.function.DoubleSupplier;

public class ShooterSubsystem extends SubsystemBase {
    private final MotorEx left, right;
    private final CachingEncoder encoder;
    private final CachingVoltageSensor battery;

    private final KalmanVelocity kalman = new KalmanVelocity();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime readyTimer = new ElapsedTime();
    private final ElapsedTime stallTimer = new ElapsedTime();

    private double target = 0;
    private double rawRpm = 0;
    private double power = 0;
    private double manualPower = Double.NaN;
    private boolean ready = false;
    private boolean encoderDead = false;

    public ShooterSubsystem(MotorEx right, MotorEx left, CachingEncoder encoder, CachingVoltageSensor battery) {
        this.left = left;
        this.right = right;
        this.encoder = encoder;
        this.battery = battery;

        setDefaultCommand(new RunCommand(() -> target = 0, this));
    }

    @Override
    public void periodic() {
        readVelocity();

        if (isOpenLoop()) {
            power = manualPower;
            stallTimer.reset();
        } else if (target <= 0) {
            power = 0;
            encoderDead = false;
            stallTimer.reset();
        } else {
            power = closedLoop();
            watchEncoder();
        }

        double output = power * 13 / battery.getVoltage();
        left.set(output);
        right.set(output);

        updateReady();
    }

    private void readVelocity() {
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();

        rawRpm = encoder.getVelocity() * 60 / left.getCPR();
        kalman.update(rawRpm, dt, kalmanQ, kalmanR);
    }

    private double closedLoop() {
        double feedforward = kS + kV * target;
        if (encoderDead) return feedforward;

        double error = target - getRpm();
        if (error > target * fullPowerGate) return 1;

        return MathUtils.clamp(feedforward + kP * error, 0, 1);
    }

    private void watchEncoder() {
        boolean pushingButNotSpinning = power >= encoderFaultPower && getRpm() < encoderFaultRpm;
        if (!pushingButNotSpinning) stallTimer.reset();
        if (stallTimer.milliseconds() > encoderFaultMs) encoderDead = true;
    }

    private void updateReady() {
        boolean close = target > 0 && Math.abs(target - getRpm()) < tolerance;
        if (!close) readyTimer.reset();
        ready = close && readyTimer.milliseconds() >= readyDebounceMs;
    }

    public Command spinUp(DoubleSupplier rpm) {
        return new RunCommand(() -> target = rpm.getAsDouble(), this);
    }

    public Command stop() {
        return new InstantCommand(() -> target = 0);
    }

    public void setTargetRPM(double rpm) {
        target = rpm;
    }

    public void setOpenLoopPower(double power) {
        manualPower = MathUtils.clamp(power, 0, 1);
    }

    public void clearOpenLoop() {
        manualPower = Double.NaN;
    }

    public boolean isOpenLoop() {
        return !Double.isNaN(manualPower);
    }

    public double getRpm() {
        return kalman.getVel();
    }

    public double getRawRpm() {
        return rawRpm;
    }

    public double getRpmPerSec() {
        return kalman.getAccel();
    }

    public double getTargetRPM() {
        return target;
    }

    public double getPower() {
        return power;
    }

    public boolean isReady() {
        return ready;
    }

    public void telemetry(DriverTelemetry tel) {
        tel.header("shooter");
        tel.add("target rpm", target);
        tel.add("rpm", getRpm());
        tel.add("raw rpm", rawRpm);
        tel.add("rpm/s", getRpmPerSec());
        tel.add("error", target - getRpm());
        tel.add("power", power);
        tel.status("ready", ready);
        tel.status("encoder ok", !encoderDead);
    }
}
