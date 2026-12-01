package org.firstinspires.ftc.teamcode.dihbot.robot;

import static org.firstinspires.ftc.teamcode.dihbot.utils.Field.Consts.resetPoseBlue;
import static org.firstinspires.ftc.teamcode.dihbot.utils.Field.Consts.resetPoseBlueSecond;
import static org.firstinspires.ftc.teamcode.dihbot.utils.Field.Consts.resetPoseRed;
import static org.firstinspires.ftc.teamcode.dihbot.utils.Field.Consts.resetPoseRedSecond;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.StartEndCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.command.button.GamepadButton;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import java.util.function.BooleanSupplier;

import org.firstinspires.ftc.teamcode.dihbot.commands.shooter.ShootPoseCommand;
import org.firstinspires.ftc.teamcode.dihbot.commands.shooter.ShootRpmCommand;
import org.firstinspires.ftc.teamcode.dihbot.commands.turret.TurretHybridCommand;
import org.firstinspires.ftc.teamcode.dihbot.consts.TeleOpConsts;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.PushbackSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.utils.Field.Alliance;
import org.firstinspires.ftc.teamcode.dihbot.utils.Field.Hives;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class RobotBinds extends RobotContainer {
    private final Hives hives;
    private final GoBildaPinpointDriver pinpoint;
    private final TurretHybridCommand turretAim;

    public RobotBinds(HardwareMap hw, Alliance alliance) {
        super(hw, alliance);
        hives = new Hives(alliance);
        pinpoint = hw.tryGet(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());

        Follower follower = getFollower();
        if (follower != null) {
            turretAim = new TurretHybridCommand(
                    () -> hives.getHive(() -> follower.pose().y()),
                    getTurretSubsystem(),
                    follower::pose,
                    follower::velocity,
                    getLimelightSubsystem(),
                    () -> hives.getHiveCluster(() -> follower.pose().y()));
            getTurretSubsystem().setDefaultCommand(turretAim);
        } else {
            turretAim = null;
        }
    }

    public void bindButtons(GamepadEx gp) {
        IntakeSubsystem intake = getIntakeSubsystem();
        PushbackSubsystem pushback = getPushbackSubsystem();
        boolean poseShot = getFollower() != null;
        BooleanSupplier shooting = () -> gp.getButton(GamepadKeys.Button.LEFT_BUMPER)
                || (poseShot && gp.getButton(GamepadKeys.Button.RIGHT_BUMPER));

        new GamepadButton(gp, GamepadKeys.Button.LEFT_BUMPER)
                .whileHeld(new ShootRpmCommand(
                        () -> TeleOpConsts.teleOpRPM,
                        getShooterSubsystem(), getStopperSubsystem(), intake
                ), false);

        if (poseShot) {
            new GamepadButton(gp, GamepadKeys.Button.RIGHT_BUMPER)
                    .whileHeld(new ShootPoseCommand(
                            () -> getFollower().pose(), hives::getHive, this
                    ), false);
        }

        new Trigger(() -> gp.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > TeleOpConsts.triggerThreshold
                && !shooting.getAsBoolean())
                .whileActiveOnce(new StartEndCommand(intake::intake, intake::stop, intake));

        new Trigger(() -> gp.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > TeleOpConsts.triggerThreshold
                && !shooting.getAsBoolean())
                .whileActiveOnce(new StartEndCommand(intake::outtake, intake::stop, intake));

        new GamepadButton(gp, GamepadKeys.Button.CIRCLE)
                .toggleWhenPressed(new StartEndCommand(pushback::open, pushback::close, pushback));

        new GamepadButton(gp, GamepadKeys.Button.OPTIONS)
                .whenPressed(resetPose(getAlliance() == Alliance.RED ? resetPoseRed : resetPoseBlue));

        new GamepadButton(gp, GamepadKeys.Button.SHARE)
                .whenPressed(resetPose(getAlliance() == Alliance.RED ? resetPoseRedSecond : resetPoseBlueSecond));
    }

    public void update() {
        Follower follower = getFollower();
        if (follower == null) return;
        follower.update();
        getMotion().update(follower.pose(), follower.velocity());
        hives.selectNearest(follower.pose().y());
    }

    private Command resetPose(Pose pose) {
        ElapsedTime waitTimer = new ElapsedTime();
        return new SequentialCommandGroup(
                new InstantCommand(() -> {
                    if (pinpoint != null) pinpoint.recalibrateIMU();
                    waitTimer.reset();
                }),
                new WaitUntilCommand(() -> waitTimer.milliseconds() >= TeleOpConsts.resetWaitMs),
                new InstantCommand(() -> {
                    if (getFollower() != null) getFollower().setPose(pose);
                    if (turretAim != null) turretAim.resetOffset();
                })
        );
    }

    public Hives getHives() {
        return hives;
    }

    public TurretHybridCommand getTurretAim() {
        return turretAim;
    }
}
