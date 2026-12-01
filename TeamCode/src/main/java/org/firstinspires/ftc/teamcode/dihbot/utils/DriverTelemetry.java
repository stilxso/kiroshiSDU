package org.firstinspires.ftc.teamcode.dihbot.utils;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Locale;

public class DriverTelemetry {
    private final Telemetry ds;
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
    private int decimals = 2;

    public DriverTelemetry(Telemetry ds) {
        this.ds = ds;
    }

    public void setDecimals(int decimals) {
        this.decimals = decimals;
    }

    public void add(String key, Object value) {
        String text = format(value);
        ds.addData(key, text);
        panels.addData(key, text);
    }

    public void add(String key, double value, double warn, double bad) {
        add(key, value);
    }

    public void status(String key, boolean ok) {
        add(key, ok ? "OK" : "NO");
    }

    public void line(String text) {
        ds.addLine(text);
        panels.addLine(text);
    }

    public void header(String text) {
        ds.addLine("--- " + text + " ---");
        panels.addLine(text);
    }

    public void update() {
        ds.update();
        panels.update();
    }

    private String format(Object value) {
        if (value instanceof Double || value instanceof Float) {
            return String.format(Locale.US, "%." + decimals + "f", ((Number) value).doubleValue());
        }
        return String.valueOf(value);
    }
}
