package org.firstinspires.ftc.teamcode.dihbot.robot;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.dihbot.MasterController;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.utils.DriverTelemetry;

public class RobotTelemetry {
    private final DriverTelemetry tel;
    private final RobotContainer robot;

    public RobotTelemetry(Telemetry telemetry, RobotContainer robot) {
        this.tel = new DriverTelemetry(telemetry);
        this.robot = robot;
    }

    public DriverTelemetry raw() {
        return tel;
    }

    public void shot(Pose robotPose, Pose target) {
        double[] o = robot.shotOffset(robotPose, target);
        tel.header("shot");
        tel.add("alliance", robot.getAlliance());
        if (robot.getRpmLUT().getError() != null) tel.add("rpm lut error", robot.getRpmLUT().getError());
        if (robot.getHoodLUT().getError() != null) tel.add("hood lut error", robot.getHoodLUT().getError());
        tel.add("pose", robotPose);
        tel.add("lut dx", o[0]);
        tel.add("lut dy", o[1]);
        tel.add("lut rpm", robot.shotRpm(robotPose, target));
        tel.add("lut hood", robot.shotHoodPos(robotPose, target));
    }

    public void update() {
        MasterController mc = robot.getMasterController();
        tel.header("robot");
        tel.add("loop ms", mc.getLoopTimeMs());
        tel.add("loop hz", mc.getLoopHz());
        tel.add("battery V", mc.getVoltage());

        robot.getShooterSubsystem().telemetry(tel);
        robot.getHoodSubsystem().telemetry(tel);
        robot.getTurretSubsystem().telemetry(tel);
        if (robot.getFollower() != null) robot.getMotion().telemetry(tel);

        IntakeSubsystem intake = robot.getIntakeSubsystem();
        tel.header("intake");
        tel.add("intake mA", intake.getCurrent());
        tel.status("full", intake.isFull());
        tel.status("stopper moved", robot.getStopperSubsystem().isMoved());
        tel.add("pushback pos", robot.getPushbackSubsystem().getPushbackPos());

        LimelightSubsystem ll = robot.getLimelightSubsystem();
        tel.header("limelight");
        tel.status("connected", ll.isConnected());
        tel.status("has target", ll.hasTarget());
        tel.add("frame age ms", ll.getFrameAgeMs());
        tel.add("tag id", ll.getTagId());

        tel.update();
    }
}
