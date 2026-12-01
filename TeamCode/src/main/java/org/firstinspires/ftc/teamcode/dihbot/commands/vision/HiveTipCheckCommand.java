package org.firstinspires.ftc.teamcode.dihbot.commands.vision;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.dihbot.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.utils.Field.AprilTagClusters;
import org.firstinspires.ftc.teamcode.dihbot.utils.Field.AprilTagClusters.HiveState;

import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

public class HiveTipCheckCommand extends CommandBase {

    public static double MAX_SEEN_RATIO = 0.2;

    private final LimelightSubsystem ll;
    private final Supplier<HiveState> hive;
    private final BooleanSupplier lookingAtHive;
    private final int frames;

    private int lookedFrames;
    private int seenFrames;
    private boolean tipped;

    public HiveTipCheckCommand(LimelightSubsystem ll, Supplier<HiveState> hive,
                               BooleanSupplier lookingAtHive, int frames){
        this.ll = ll;
        this.hive = hive;
        this.lookingAtHive = lookingAtHive;
        this.frames = frames;
    }

    @Override
    public void initialize() {
        lookedFrames = 0;
        seenFrames = 0;
        tipped = false;
    }

    @Override
    public void execute() {
        if (!ll.isConnected() || !ll.isNewFrame() || !lookingAtHive.getAsBoolean()) return;
        lookedFrames++;
        List<Integer> ids = AprilTagClusters.get(hive.get());
        for (LLResultTypes.FiducialResult tag : ll.getTags()) {
            if (ids.contains(tag.getFiducialId())) {
                seenFrames++;
                return;
            }
        }
    }

    @Override
    public boolean isFinished() {
        return lookedFrames >= frames;
    }

    @Override
    public void end(boolean interrupted) {
        tipped = lookedFrames >= frames && seenFrames <= lookedFrames * MAX_SEEN_RATIO;
    }

    public boolean isTipped(){
        return tipped;
    }

    public int getLookedFrames(){
        return lookedFrames;
    }

    public int getSeenFrames(){
        return seenFrames;
    }
}
