package org.firstinspires.ftc.teamcode.dihbot.opmodes.test;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.utils.DriverTelemetry;
import org.firstinspires.ftc.teamcode.dihbot.utils.Field.AprilTagClusters;

@TeleOp(name = "Test: Limelight", group = "test")
public class LimelightTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        LimelightSubsystem ll = new LimelightSubsystem(hardwareMap.tryGet(Limelight3A.class, "limelight"));
        DriverTelemetry tel = new DriverTelemetry(telemetry);

        tel.status("found in config", ll.isConnected());
        tel.update();
        waitForStart();

        while (opModeIsActive()) {
            ll.periodic();
            LLResult res = ll.getResult();

            tel.header("limelight");
            tel.status("connected", ll.isConnected());
            tel.status("running", ll.isRunning());
            tel.add("result", res == null ? "null" : (res.isValid() ? "valid" : "invalid"));
            tel.add("pipeline", res == null ? -1 : res.getPipelineIndex());
            tel.add("frame age ms", ll.getFrameAgeMs());
            tel.status("has target", ll.hasTarget());

            tel.header("tags");
            for (LLResultTypes.FiducialResult t : ll.getTags()) {
                Position p = t.getTargetPoseCameraSpace().getPosition();
                tel.add("tag " + t.getFiducialId(),
                        String.format("tx %.1f  z %.1f in  hive %s", t.getTargetXDegrees(),
                                p.unit.toInches(p.z), AprilTagClusters.fromTagId(t.getFiducialId())));
            }

            tel.header("hive tx (deg)");
            for (AprilTagClusters.HiveState h : AprilTagClusters.HiveState.values()) {
                tel.add(h.name(), ll.getHiveTx(h));
            }

            tel.header("check");
            tel.line("point camera at a hive: its tags listed, hive tx ~ 0 when centered");
            tel.line("z should match tape-measured distance");
            tel.update();
        }
        ll.stop();
        CommandScheduler.getInstance().reset();
    }
}
