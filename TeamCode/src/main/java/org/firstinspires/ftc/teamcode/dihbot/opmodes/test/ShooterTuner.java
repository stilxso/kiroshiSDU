package org.firstinspires.ftc.teamcode.dihbot.opmodes.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;

import org.firstinspires.ftc.teamcode.dihbot.consts.ShooterConsts;
import org.firstinspires.ftc.teamcode.dihbot.opmodes.KiroshiOpMode;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.utils.DriverTelemetry;

@TeleOp(name = "Test: Shooter Tuner", group = "test")
public class ShooterTuner extends KiroshiOpMode {
    private boolean openLoop = true;
    private boolean running = false;
    private double openPower = 0.3;
    private double rpm = 2000;

    @Override
    protected void onInit() {
        ShooterSubsystem shooter = robot.getShooterSubsystem();
        schedule(shooter.spinUp(() -> running && !openLoop ? rpm : 0));
    }

    @Override
    protected void handleInput() {
        if (gayporn.wasJustPressed(Button.A)) openLoop = !openLoop;
        if (gayporn.wasJustPressed(Button.X)) running = !running;

        double coarse = openLoop ? 0.05 : 100;
        double fine = openLoop ? 0.01 : 10;
        double delta = 0;
        if (gayporn.wasJustPressed(Button.DPAD_UP)) delta += coarse;
        if (gayporn.wasJustPressed(Button.DPAD_DOWN)) delta -= coarse;
        if (gayporn.wasJustPressed(Button.RIGHT_BUMPER)) delta += fine;
        if (gayporn.wasJustPressed(Button.LEFT_BUMPER)) delta -= fine;
        if (openLoop) openPower = Math.max(0, Math.min(1, openPower + delta));
        else rpm = Math.max(0, rpm + delta);

        if (gayporn.wasJustPressed(Button.Y)) {
            robot.getStopperSubsystem().open();
            robot.getIntakeSubsystem().transfer();
        }
        if (gayporn.wasJustReleased(Button.Y)) {
            robot.getStopperSubsystem().close();
            robot.getIntakeSubsystem().stop();
        }

        ShooterSubsystem shooter = robot.getShooterSubsystem();
        if (openLoop) shooter.setOpenLoopPower(running ? openPower : 0);
        else shooter.clearOpenLoop();
    }

    @Override
    protected void drive() {
    }

    @Override
    protected void addTelemetry() {
        DriverTelemetry t = tel.raw();
        ShooterSubsystem shooter = robot.getShooterSubsystem();
        t.header("shooter tuner");
        t.add("mode", openLoop ? "OPEN LOOP (kV / kS)" : "CLOSED LOOP (kP)");
        t.status("running", running);
        t.add(openLoop ? "power @13V" : "target rpm", openLoop ? openPower : rpm);
        if (openLoop && running && shooter.getFilteredVel() > 100) {
            t.add("kV if kS is right", (openPower - ShooterConsts.kS) / shooter.getFilteredVel());
        }
        t.header("controls");
        t.line("A open-loop / closed-loop | X start / stop");
        t.line("dpad up/down +-0.05 or +-100 rpm | RB/LB +-0.01 or +-10 rpm");
        t.line("hold Y = feed balls (stopper open + transfer)");
        t.header("how to");
        t.line("open loop: write down (power, filtered rpm) at 3+ powers");
        t.line("fit a line: slope = kV, power at 0 rpm = kS");
        t.line("closed loop: raise kP until recovery after Y-feed is fast, no oscillation");
    }
}
