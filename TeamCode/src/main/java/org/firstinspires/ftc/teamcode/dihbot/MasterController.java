package org.firstinspires.ftc.teamcode.dihbot;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.teamcode.dihbot.hardware.CachingEncoder;
import org.firstinspires.ftc.teamcode.dihbot.hardware.CachingVoltageSensor;

import java.util.ArrayList;
import java.util.List;

public class MasterController {
    private final List<LynxModule> hubs;
    private final List<CachingEncoder> encoders = new ArrayList<>();
    private final CachingVoltageSensor battery;
    private final HardwareMap hMap;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopTimeMs = 0;

    public MasterController(HardwareMap hMap) {
        this.hMap = hMap;

        hubs = hMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs)
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        battery = new CachingVoltageSensor(hMap);
    }

    public CachingEncoder encoder(String motorName) {
        return encoder(hMap.get(MotorEx.class, motorName));
    }

    public CachingEncoder encoder(MotorEx motor) {
        CachingEncoder enc = new CachingEncoder(motor);
        encoders.add(enc);
        return enc;
    }

    public void update() {
        loopTimeMs = loopTimer.milliseconds();
        loopTimer.reset();

        for (LynxModule hub : hubs)
            hub.clearBulkCache();

        for (CachingEncoder enc : encoders)
            enc.update();
    }

    public double getVoltage() {
        return battery.getVoltage();
    }

    public CachingVoltageSensor getBattery() {
        return battery;
    }

    public double getLoopTimeMs() {
        return loopTimeMs;
    }

    public double getLoopHz() {
        return loopTimeMs > 0 ? 1000.0 / loopTimeMs : 0;
    }
}
