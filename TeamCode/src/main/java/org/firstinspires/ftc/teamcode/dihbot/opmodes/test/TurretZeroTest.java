package org.firstinspires.ftc.teamcode.dihbot.opmodes.test;

import static org.firstinspires.ftc.teamcode.dihbot.consts.TurretConsts.*;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;

import org.firstinspires.ftc.teamcode.dihbot.utils.DriverTelemetry;

@TeleOp(name = "Test: Turret Zero", group = "test")
public class TurretZeroTest extends LinearOpMode {
    private static final double COARSE = 0.01;
    private static final double FINE = 0.001;

    @Override
    public void runOpMode() {
        Servo turretL = hardwareMap.get(Servo.class, "turretL");
        Servo turretR = hardwareMap.get(Servo.class, "turretR");
        GamepadEx gp = new GamepadEx(gamepad1);
        DriverTelemetry tel = new DriverTelemetry(telemetry);

        double pos = centerPos;
        boolean ninety = false;

        tel.add("controls", "dpad up/down +-0.01 | RB/LB +-0.001");
        tel.add("", "A center | B toggle center / +90 deg | X min | Y max");
        tel.add("", "servos move only after START");
        tel.update();
        waitForStart();

        while (opModeIsActive()) {
            gp.readButtons();

            if (gp.wasJustPressed(Button.DPAD_UP)) pos += COARSE;
            if (gp.wasJustPressed(Button.DPAD_DOWN)) pos -= COARSE;
            if (gp.wasJustPressed(Button.RIGHT_BUMPER)) pos += FINE;
            if (gp.wasJustPressed(Button.LEFT_BUMPER)) pos -= FINE;
            if (gp.wasJustPressed(Button.A)) {
                pos = centerPos;
                ninety = false;
            }
            if (gp.wasJustPressed(Button.B) && servoPrice != 0) {
                ninety = !ninety;
                pos = ninety ? centerPos + 90 * servoPrice : centerPos;
            }
            if (gp.wasJustPressed(Button.X)) pos = minPos;
            if (gp.wasJustPressed(Button.Y)) pos = maxPos;
            pos = Range.clip(pos, 0, 1);

            turretL.setPosition(pos);
            turretR.setPosition(pos);

            tel.header("turret");
            tel.setDecimals(3);
            tel.add("pos", pos);
            tel.add("centerPos (const)", centerPos);
            tel.add("servoPrice (const)", servoPrice);
            tel.add("min / max (const)", minPos + " / " + maxPos);
            tel.add("angle from center", servoPrice != 0 ? (pos - centerPos) / servoPrice : Double.NaN);
            tel.status("90 deg check", ninety);
            tel.status("inside min/max", pos >= minPos && pos <= maxPos);
            tel.header("how to");
            tel.add("1", "dpad/bumpers until turret points straight ahead -> copy pos to centerPos");
            tel.add("2", "move to two marked angles, servoPrice = delta pos / delta deg");
            tel.add("3", "B must turn exactly 90 deg; wrong side -> flip servoPrice sign");
            tel.add("4", "find both cable / hard-stop limits -> minPos, maxPos");
            tel.update();
        }
    }
}
