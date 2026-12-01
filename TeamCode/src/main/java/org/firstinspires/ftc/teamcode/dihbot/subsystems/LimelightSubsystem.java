package org.firstinspires.ftc.teamcode.dihbot.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.dihbot.consts.LLConsts;
import org.firstinspires.ftc.teamcode.dihbot.utils.Field.AprilTagClusters;

import java.util.Collections;
import java.util.List;

public class LimelightSubsystem extends SubsystemBase {
    private final Limelight3A limelight;
    private LLResult result;
    private boolean running = false;
    private long lastStamp = 0;
    private boolean newFrame = false;

    public LimelightSubsystem(Limelight3A limelight){
        this.limelight = limelight;
        if (limelight == null) return;
        limelight.pipelineSwitch(LLConsts.pipeline);
        start();
    }

    @Override
    public void periodic() {
        super.periodic();
        if (running) result = limelight.getLatestResult();

        long stamp = result != null ? result.getControlHubTimeStamp() : 0;
        newFrame = result != null && stamp != lastStamp;
        lastStamp = stamp;
    }

    public double getFrameAgeMs(){
        if (result == null) return Double.POSITIVE_INFINITY;
        return result.getStaleness() + result.getCaptureLatency() + result.getTargetingLatency();
    }

    public boolean isConnected(){
        return limelight != null && limelight.isConnected();
    }

    public boolean isNewFrame(){
        return newFrame;
    }

    public double getHiveTx(AprilTagClusters.HiveState cluster){
        double sum = 0;
        int count = 0;
        List<Integer> ids = AprilTagClusters.get(cluster);
        for (LLResultTypes.FiducialResult tag : getTags()){
            if (!ids.contains(tag.getFiducialId())) continue;
            Position p = tag.getTargetPoseCameraSpace().getPosition();
            double z = Math.abs(p.unit.toInches(p.z));
            if (z > 1) {
                double x = p.unit.toInches(p.x) - AprilTagClusters.getOffsetInches(tag.getFiducialId());
                sum += Math.toDegrees(Math.atan2(x, z));
            } else {
                sum += tag.getTargetXDegrees();
            }
            count++;
        }
        return count > 0 ? sum / count : Double.NaN;
    }

    public void start(){
        if (limelight == null) return;
        limelight.start();
        running = true;
    }

    public void stop(){
        if (limelight == null) return;
        limelight.stop();
        running = false;
        result = null;
    }

    public void setPipeline(int pipeline){
        if (limelight == null) return;
        limelight.pipelineSwitch(pipeline);
    }

    public boolean hasTarget(){

        return result != null && result.isValid() && getFrameAgeMs() < LLConsts.maxStalenessMs;
    }

    public double getTx(){
        return hasTarget() ? result.getTx() : 0;
    }

    public double getTy(){
        return hasTarget() ? result.getTy() : 0;
    }

    public double getTa(){
        return hasTarget() ? result.getTa() : 0;
    }

    public double getStaleness(){
        return result != null ? result.getStaleness() : -1;
    }

    public int getTagId(){
        if (!hasTarget()) return -1;
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        return tags.isEmpty() ? -1 : tags.get(0).getFiducialId();
    }

    public List<LLResultTypes.FiducialResult> getTags(){
        if (!hasTarget()) return Collections.emptyList();
        return result.getFiducialResults();
    }

    public boolean isRunning(){
        return running;
    }

    public LLResult getResult(){
        return result;
    }
}
