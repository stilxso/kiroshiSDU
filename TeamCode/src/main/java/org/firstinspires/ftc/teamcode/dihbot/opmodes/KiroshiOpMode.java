package org.firstinspires.ftc.teamcode.dihbot.opmodes;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;

import org.firstinspires.ftc.teamcode.dihbot.robot.RobotBinds;
import org.firstinspires.ftc.teamcode.dihbot.robot.RobotTelemetry;
import org.firstinspires.ftc.teamcode.dihbot.utils.Field.Alliance;
import org.firstinspires.ftc.teamcode.dihbot.utils.Field.Saver;

public abstract class KiroshiOpMode extends CommandOpMode {
    protected RobotBinds robot;
    protected Follower follower;
    protected GamepadEx gayporn;
    protected RobotTelemetry tel;
    protected Pose autoEndPose;

    @Override
    public final void initialize() {
        CommandScheduler.getInstance().reset();
        autoEndPose = Saver.takeAutoEndPose();
        preInit();
        build();
        initTelemetry();
    }

    @Override
    public final void initialize_loop() {
        Alliance next = selectAlliance(robot.getAlliance());
        if (next != robot.getAlliance()) {
            Saver.setAlliance(next);
            autoEndPose = null;
            CommandScheduler.getInstance().reset();
            build();
        }
        initTelemetry();
    }

    @Override
    public final void run() {
        robot.startLoop();

        gayporn.readButtons();
        handleInput();
        drive();
        robot.update();

        super.run();

        if (follower != null) tel.shot(follower.pose(), robot.getHives().getHive());
        addTelemetry();
        tel.update();
    }

    protected abstract void onInit();

    protected void preInit() {}

    protected Alliance selectAlliance(Alliance current) {
        return current;
    }

    protected void drive() {
        if (follower == null) return;
        double s = robot.getAlliance() == Alliance.BLUE ? 1 : -1;
        DrivePowers field = ManualDrive.fieldCentric(
                s * gamepad1.left_stick_y,
                s * gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        );
        follower.manual(field);
    }

    protected void handleInput() {}

    protected void addTelemetry() {}

    private void build() {
        robot = new RobotBinds(hardwareMap, Saver.getAlliance());
        follower = robot.getFollower();
        gayporn = new GamepadEx(gamepad1);
        tel = new RobotTelemetry(telemetry, robot);

        robot.getStopperSubsystem().close();

        onInit();
    }

    private void initTelemetry() {
        tel.raw().add("alliance", robot.getAlliance());
        tel.raw().status("follower", follower != null);
        tel.raw().status("limelight", robot.getLimelightSubsystem().isConnected());
        tel.raw().status("auto end pose", autoEndPose != null);
        tel.raw().update();
    }
}
