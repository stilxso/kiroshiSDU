package org.firstinspires.ftc.teamcode.dihbot.hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

public class CachingVoltageSensor {
    private final VoltageSensor sensor;
    private double voltage;
    private long lastTimeNs;
    private long intervalNs = 200_000_000L;

    public CachingVoltageSensor(HardwareMap hMap) {
        this(hMap.getAll(VoltageSensor.class).iterator().next());
    }

    public CachingVoltageSensor(HardwareMap hMap, String hubName) {
        this(hMap.voltageSensor.get(hubName));
    }

    public CachingVoltageSensor(VoltageSensor sensor) {
        this.sensor = sensor;
        forceRead();
    }

    public double getVoltage() {
        if (System.nanoTime() - lastTimeNs > intervalNs) forceRead();
        return voltage;
    }

    public double forceRead() {
        double v = sensor.getVoltage();
        if (v > 0) voltage = v;
        else if (voltage == 0) voltage = 12.0;
        lastTimeNs = System.nanoTime();
        return voltage;
    }

    public void setIntervalMs(long millis) {
        intervalNs = millis * 1_000_000L;
    }
}
