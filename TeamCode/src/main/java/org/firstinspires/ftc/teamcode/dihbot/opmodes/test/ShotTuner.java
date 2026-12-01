package org.firstinspires.ftc.teamcode.dihbot.opmodes.test;

import static org.firstinspires.ftc.teamcode.dihbot.utils.Field.Consts.resetPoseBlue;
import static org.firstinspires.ftc.teamcode.dihbot.utils.Field.Consts.resetPoseRed;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.StartEndCommand;
import com.seattlesolvers.solverslib.command.button.GamepadButton;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;

import org.firstinspires.ftc.teamcode.dihbot.commands.hood.HoodTrackCommand;
import org.firstinspires.ftc.teamcode.dihbot.commands.shooter.ShootRpmCommand;
import org.firstinspires.ftc.teamcode.dihbot.consts.HoodConsts;
import org.firstinspires.ftc.teamcode.dihbot.consts.TeleOpConsts;
import org.firstinspires.ftc.teamcode.dihbot.opmodes.KiroshiOpMode;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.utils.DriverTelemetry;
import org.firstinspires.ftc.teamcode.dihbot.utils.Field.Alliance;

@TeleOp(name = "Test: Shot Table Tuner", group = "test")
public class ShotTuner extends KiroshiOpMode {
    private double rpm = TeleOpConsts.teleOpRPM;
    private double hoodPos = HoodConsts.restPos;
    private HoodTrackCommand hoodTrack;

    @Override
    protected Alliance selectAlliance(Alliance current) {
        if (gamepad1.x) return Alliance.BLUE;
        if (gamepad1.b) return Alliance.RED;
        return current;
    }

    @Override
    protected void onInit() {
        IntakeSubsystem intake = robot.getIntakeSubsystem();

        hoodTrack = new HoodTrackCommand(robot.getHoodSubsystem(), robot.getShooterSubsystem(), () -> hoodPos);
        new GamepadButton(gayporn, Button.RIGHT_BUMPER)
                .whileHeld(new ShootRpmCommand(() -> rpm,
                        robot.getShooterSubsystem(), robot.getStopperSubsystem(), intake, hoodTrack), false);

        new Trigger(() -> gayporn.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > TeleOpConsts.triggerThreshold
                && !gayporn.getButton(Button.RIGHT_BUMPER))
                .whileActiveOnce(new StartEndCommand(intake::intake, intake::stop, intake));
        new Trigger(() -> gayporn.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > TeleOpConsts.triggerThreshold
                && !gayporn.getButton(Button.RIGHT_BUMPER))
                .whileActiveOnce(new StartEndCommand(intake::outtake, intake::stop, intake));

        if (follower != null) {
            if (autoEndPose != null) follower.setPose(autoEndPose);
            else follower.setPose(robot.getAlliance() == Alliance.RED ? resetPoseRed : resetPoseBlue);
        }
    }

    @Override
    protected void handleInput() {
        if (gayporn.wasJustPressed(Button.DPAD_UP)) rpm += 25;
        if (gayporn.wasJustPressed(Button.DPAD_DOWN)) rpm = Math.max(0, rpm - 25);
        if (gayporn.wasJustPressed(Button.DPAD_RIGHT)) hoodPos += 0.01;
        if (gayporn.wasJustPressed(Button.DPAD_LEFT)) hoodPos -= 0.01;
        hoodPos = Math.max(HoodConsts.minPos, Math.min(HoodConsts.maxPos, hoodPos));

        if (gayporn.wasJustPressed(Button.A) && follower != null) {
            rpm = robot.shotRpm(follower.pose(), robot.getHives().getHive());
            hoodPos = robot.shotHoodPos(follower.pose(), robot.getHives().getHive());
        }
    }

    @Override
    protected void addTelemetry() {
        DriverTelemetry t = tel.raw();
        t.header("manual shot");
        t.add("rpm", rpm);
        t.add("hood", hoodPos);
        t.add("hood comp", hoodTrack.getComp());
        t.header("controls");
        t.line("drive normally | RT/LT intake | hold RB = shoot with manual rpm + hood");
        t.line("dpad up/down rpm +-25 | dpad right/left hood +-0.01 | A load table values here");
        t.header("how to");
        t.line("drive to a grid spot: lut dx / lut dy must equal a dx/dy grid value");
        t.line("adjust rpm + hood until RB scores every time, prefer the lowest rpm");
        t.line("write rpm -> ShooterConsts.rpm[i][j], hood -> HoodConsts.pos[i][j]");
        t.line("i = index of dx, j = index of dy");
    }
}
