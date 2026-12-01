package org.firstinspires.ftc.teamcode.dihbot.opmodes.test;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.dihbot.utils.DriverTelemetry;

import java.util.List;

@TeleOp(name = "Test: Motors + Encoders", group = "test")
public class MotorEncoderTest extends LinearOpMode {
    private static final String[] NAMES = {"lfd", "rfd", "lbd", "rbd", "shooterL", "shooterR", "intakeL", "intakeR"};
    private static final int DRIVE_COUNT = 4;

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        DcMotorEx[] motors = new DcMotorEx[NAMES.length];
        for (int i = 0; i < NAMES.length; i++) {
            motors[i] = hardwareMap.tryGet(DcMotorEx.class, NAMES[i]);
            if (motors[i] != null) {
                motors[i].setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            }
        }

        GamepadEx gp = new GamepadEx(gamepad1);
        DriverTelemetry tel = new DriverTelemetry(telemetry);
        int sel = 0;
        double scale = 0.3;
        boolean allDrive = false;

        tel.line("X / B prev / next motor | left stick Y = power");
        tel.line("dpad up/down max power +-0.1 | Y all drive motors | A reset encoders");
        tel.line("raw hardware: no inversion from code, only config direction");
        tel.update();
        waitForStart();

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            gp.readButtons();

            if (gp.wasJustPressed(Button.B)) sel = (sel + 1) % NAMES.length;
            if (gp.wasJustPressed(Button.X)) sel = (sel + NAMES.length - 1) % NAMES.length;
            if (gp.wasJustPressed(Button.DPAD_UP)) scale = Math.min(1, scale + 0.1);
            if (gp.wasJustPressed(Button.DPAD_DOWN)) scale = Math.max(0.1, scale - 0.1);
            if (gp.wasJustPressed(Button.Y)) allDrive = !allDrive;
            if (gp.wasJustPressed(Button.A)) {
                for (DcMotorEx m : motors) {
                    if (m == null) continue;
                    m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                    m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                }
            }

            double power = Range.clip(-gamepad1.left_stick_y, -1, 1) * scale;
            for (int i = 0; i < NAMES.length; i++) {
                if (motors[i] == null) continue;
                boolean active = allDrive ? i < DRIVE_COUNT : i == sel;
                motors[i].setPower(active ? power : 0);
            }

            tel.header(allDrive ? "ALL DRIVE MOTORS" : "selected: " + NAMES[sel]);
            tel.add("power", power);
            tel.add("max power", scale);
            DcMotorEx m = motors[sel];
            tel.status("found in config", m != null);
            if (m != null) {
                double tpr = m.getMotorType().getTicksPerRev();
                tel.add("direction (config)", m.getDirection());
                tel.add("position", m.getCurrentPosition());
                tel.add("velocity tps", m.getVelocity());
                tel.add("rpm", tpr > 0 ? m.getVelocity() * 60 / tpr : Double.NaN);
                tel.add("current A", m.getCurrent(CurrentUnit.AMPS));
            }
            tel.header("all encoders");
            for (int i = 0; i < NAMES.length; i++) {
                tel.add(NAMES[i], motors[i] == null ? "missing" : String.valueOf(motors[i].getCurrentPosition()));
            }
            tel.header("check");
            tel.line("+ power -> mechanism goes the 'forward' way AND position goes up");
            tel.line("position stuck at 0 while spinning -> encoder cable / port");
            tel.line("drive: with Y, all four wheels must push forward");
            tel.update();
        }
    }
}
