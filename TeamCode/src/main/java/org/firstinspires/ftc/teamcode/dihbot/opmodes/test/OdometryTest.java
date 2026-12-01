package org.firstinspires.ftc.teamcode.dihbot.opmodes.test;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;

import org.firstinspires.ftc.teamcode.dihbot.utils.DriverTelemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@TeleOp(name = "Test: Odometry", group = "test")
public class OdometryTest extends LinearOpMode {
    private static final double DRIVE_SCALE = 0.4;

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        Follower follower = Constants.create(hardwareMap);
        GamepadEx gp = new GamepadEx(gamepad1);
        DriverTelemetry tel = new DriverTelemetry(telemetry);
        boolean driveEnabled = false;

        tel.status("follower", follower != null);
        tel.line("A reset pose to (0, 0, 0) | Y toggle driving (robot-centric, 40%)");
        tel.line("driving is OFF by default: push the robot by hand");
        tel.update();
        waitForStart();
        if (follower == null) return;
        follower.setPose(new Pose(0, 0, 0));

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            gp.readButtons();

            if (gp.wasJustPressed(Button.A)) follower.setPose(new Pose(0, 0, 0));
            if (gp.wasJustPressed(Button.Y)) driveEnabled = !driveEnabled;

            follower.manual(driveEnabled
                    ? new DrivePowers(
                            -gamepad1.left_stick_y * DRIVE_SCALE,
                            -gamepad1.left_stick_x * DRIVE_SCALE,
                            -gamepad1.right_stick_x * DRIVE_SCALE)
                    : new DrivePowers(0, 0, 0));
            follower.update();

            Pose pose = follower.pose();
            Velocity vel = follower.velocity();
            tel.header("pose");
            tel.add("x in", pose.x());
            tel.add("y in", pose.y());
            tel.add("heading deg", Math.toDegrees(pose.heading()));
            tel.header("velocity");
            tel.add("vx in/s", vel.vx);
            tel.add("vy in/s", vel.vy);
            tel.add("omega deg/s", Math.toDegrees(vel.omega));
            tel.status("driving", driveEnabled);
            tel.header("check");
            tel.line("push forward 24in -> x ~ +24, y ~ 0");
            tel.line("push left 24in -> y ~ +24, x ~ 0");
            tel.line("turn 90 deg left -> heading ~ +90, x/y ~ 0");
            tel.line("wrong sign -> pod direction | x/y move on turn -> pod offsets");
            tel.update();
        }
    }
}
