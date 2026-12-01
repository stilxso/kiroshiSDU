package org.firstinspires.ftc.teamcode.dihbot.utils.Field;

import java.util.List;
import java.util.Map;

public final class AprilTagClusters {
    public enum HiveState {
        RedAudience,
        Red,
        BlueAudience,
        Blue;

        public Alliance getAlliance(){
            return this == RedAudience || this == Red ? Alliance.RED : Alliance.BLUE;
        }
    }

    private static final Map<HiveState, List<Integer>> TAGS = Map.of(
            HiveState.RedAudience, List.of(34, 35, 36, 37),
            HiveState.Red, List.of(33, 32, 31, 30),
            HiveState.BlueAudience, List.of(38, 39, 40, 41),
            HiveState.Blue, List.of(45, 44, 43, 42)
    );

    private static final double[] OFFSETS_IN = {-6.5, -2.75, 2.75, 6.5};

    private AprilTagClusters(){}

    public static double getOffsetInches(int id){
        HiveState state = fromTagId(id);
        if (state == null) return Double.NaN;
        return OFFSETS_IN[TAGS.get(state).indexOf(id)];
    }

    public static HiveState fromTagId(int id){
        for (Map.Entry<HiveState, List<Integer>> e : TAGS.entrySet()){
            if (e.getValue().contains(id)) return e.getKey();
        }
        return null;
    }

    public static List<Integer> get(HiveState state){
        return TAGS.get(state);
    }
}
