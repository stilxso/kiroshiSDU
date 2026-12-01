package org.firstinspires.ftc.teamcode.dihbot.utils.Field;

import static org.firstinspires.ftc.teamcode.dihbot.utils.Field.Consts.blueHive;
import static org.firstinspires.ftc.teamcode.dihbot.utils.Field.Consts.fallenAngelOffsetY;
import static org.firstinspires.ftc.teamcode.dihbot.utils.Field.Consts.redHive;
import static org.firstinspires.ftc.teamcode.dihbot.utils.Field.Consts.tipLostMs;
import static org.firstinspires.ftc.teamcode.dihbot.utils.Field.Consts.tipOtherMs;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;
import java.util.function.DoubleSupplier;

public class Hives {

    private final Alliance alliance;

    private boolean isFallenAngel = false;
    private boolean detectedFallen = false;
    private final ElapsedTime lostTimer = new ElapsedTime();

    public Hives(Alliance alliance){
        this.alliance = alliance;
    }

    public void updateHive(){
        isFallenAngel = !isFallenAngel;
    }

    public Pose getHive(){
        return cell(isFallenAngel);
    }

    public Pose getHive(DoubleSupplier robotY){
        return cell(isFallenFor(robotY.getAsDouble()));
    }

    public void setFallenAngel(boolean fallenAngel){
        isFallenAngel = fallenAngel;
    }

    public void selectNearest(double robotY){
        isFallenAngel = isFallenFor(robotY);
    }

    public void updateFromTags(List<LLResultTypes.FiducialResult> tags, boolean lookingAtHive){
        boolean seesCurrent = false;
        boolean seesOther = false;
        for (LLResultTypes.FiducialResult tag : tags) {
            AprilTagClusters.HiveState state = AprilTagClusters.fromTagId(tag.getFiducialId());
            if (state == cluster(detectedFallen)) seesCurrent = true;
            else if (state == cluster(!detectedFallen)) seesOther = true;
        }

        if (seesCurrent || (!seesOther && !lookingAtHive)) {
            lostTimer.reset();
            return;
        }

        if (lostTimer.milliseconds() > (seesOther ? tipOtherMs : tipLostMs)) {
            detectedFallen = !detectedFallen;
            lostTimer.reset();
        }
    }

    public boolean isDetectedFallen(){
        return detectedFallen;
    }

    public AprilTagClusters.HiveState getHiveCluster(){
        return cluster(isFallenAngel);
    }

    public AprilTagClusters.HiveState getHiveCluster(DoubleSupplier robotY){
        return cluster(isFallenFor(robotY.getAsDouble()));
    }

    public Alliance getAlliance(){
        return alliance;
    }

    public boolean isFallenAngel(){
        return isFallenAngel;
    }

    private boolean isFallenFor(double robotY){
        return alliance == Alliance.RED ? robotY > 72 : robotY <= 72;
    }

    private Pose cell(boolean fallen){
        Pose base = alliance == Alliance.RED ? redHive : blueHive;
        if (!fallen) return base;
        double dy = alliance == Alliance.BLUE ? -fallenAngelOffsetY : fallenAngelOffsetY;
        return new Pose(base.x(), base.y() + dy);
    }

    private AprilTagClusters.HiveState cluster(boolean fallen){
        if (alliance == Alliance.RED) return fallen ? AprilTagClusters.HiveState.Red : AprilTagClusters.HiveState.RedAudience;
        return fallen ? AprilTagClusters.HiveState.BlueAudience : AprilTagClusters.HiveState.Blue;
    }
}
