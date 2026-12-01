package org.firstinspires.ftc.teamcode.dihbot.utils.Field;

import com.pedropathing.math.Pose;

public final class Saver {
    private static Pose autoEndPose = null;
    private static Alliance alliance = Alliance.RED;

    private Saver() {}

    public static Alliance getAlliance() {
        return alliance;
    }

    public static void setAlliance(Alliance alliance) {
        Saver.alliance = alliance;
    }

    public static void saveAutoEndPose(Pose pose) {
        autoEndPose = pose;
    }

    public static Pose takeAutoEndPose() {
        Pose pose = autoEndPose;
        autoEndPose = null;
        return pose;
    }
}
