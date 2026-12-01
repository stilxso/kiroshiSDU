package org.firstinspires.ftc.teamcode.dihbot.opmodes.teleOp;

import static org.firstinspires.ftc.teamcode.dihbot.utils.Field.Consts.resetPoseBlue;
import static org.firstinspires.ftc.teamcode.dihbot.utils.Field.Consts.resetPoseRed;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.dihbot.opmodes.KiroshiOpMode;
import org.firstinspires.ftc.teamcode.dihbot.utils.Field.Alliance;

@TeleOp
public class DonDonGandonDanila777 extends KiroshiOpMode {

    @Override
    protected Alliance selectAlliance(Alliance current) {
        if (gamepad1.x) return Alliance.BLUE;
        if (gamepad1.b) return Alliance.RED;
        return current;
    }

    @Override
    protected void onInit() {
        robot.bindButtons(gayporn);

        if (follower != null) {
            if (autoEndPose != null) follower.setPose(autoEndPose);
            else follower.setPose(robot.getAlliance() == Alliance.RED ? resetPoseRed : resetPoseBlue);
        }
    }
}
