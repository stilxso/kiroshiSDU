package org.firstinspires.ftc.teamcode.dihbot.opmodes.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;

import org.firstinspires.ftc.teamcode.dihbot.consts.HoodConsts;
import org.firstinspires.ftc.teamcode.dihbot.consts.PbConsts;
import org.firstinspires.ftc.teamcode.dihbot.consts.StopperConsts;
import org.firstinspires.ftc.teamcode.dihbot.utils.DriverTelemetry;

@TeleOp(name = "Test: Servo Tuner", group = "test")
public class ServoTuner extends LinearOpMode {
    private static final String[] NAMES = {"hood", "stopper", "pushback"};
    private static final double COARSE = 0.01;
    private static final double FINE = 0.001;

    @Override
    public void runOpMode() {
        Servo[] servos = new Servo[NAMES.length];
        for (int i = 0; i < NAMES.length; i++) servos[i] = hardwareMap.tryGet(Servo.class, NAMES[i]);

        double[] pos = {HoodConsts.restPos, StopperConsts.closedPos, PbConsts.closedPos};
        boolean[] touched = new boolean[NAMES.length];
        int sel = 0;

        GamepadEx gp = new GamepadEx(gamepad1);
        DriverTelemetry tel = new DriverTelemetry(telemetry);
        tel.setDecimals(3);

        tel.add("controls", "X / B prev / next servo");
        tel.add("", "dpad up/down +-0.01 | RB/LB +-0.001 | A send to servo");
        tel.add("", "a servo gets no signal until you touch it");
        tel.update();
        waitForStart();

        while (opModeIsActive()) {
            gp.readButtons();

            if (gp.wasJustPressed(Button.B)) sel = (sel + 1) % NAMES.length;
            if (gp.wasJustPressed(Button.X)) sel = (sel + NAMES.length - 1) % NAMES.length;

            double delta = 0;
            if (gp.wasJustPressed(Button.DPAD_UP)) delta += COARSE;
            if (gp.wasJustPressed(Button.DPAD_DOWN)) delta -= COARSE;
            if (gp.wasJustPressed(Button.RIGHT_BUMPER)) delta += FINE;
            if (gp.wasJustPressed(Button.LEFT_BUMPER)) delta -= FINE;
            if (delta != 0 || gp.wasJustPressed(Button.A)) touched[sel] = true;
            pos[sel] = Range.clip(pos[sel] + delta, 0, 1);

            for (int i = 0; i < NAMES.length; i++) {
                if (servos[i] != null && touched[i]) servos[i].setPosition(pos[i]);
            }

            tel.header("selected: " + NAMES[sel]);
            tel.status("found in config", servos[sel] != null);
            tel.status("powered", touched[sel]);
            tel.add("pos", pos[sel]);
            tel.header("consts");
            tel.add("hood min / max / rest", HoodConsts.minPos + " / " + HoodConsts.maxPos + " / " + HoodConsts.restPos);
            tel.add("stopper open / closed", StopperConsts.openPos + " / " + StopperConsts.closedPos);
            tel.add("pushback open / closed", PbConsts.openPos + " / " + PbConsts.closedPos);
            tel.header("all");
            for (int i = 0; i < NAMES.length; i++) {
                tel.add(NAMES[i], touched[i] ? String.format("%.3f", pos[i]) : "off");
            }
            tel.update();
        }
    }
}
