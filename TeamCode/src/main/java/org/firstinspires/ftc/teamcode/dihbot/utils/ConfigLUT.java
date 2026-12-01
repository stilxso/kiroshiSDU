package org.firstinspires.ftc.teamcode.dihbot.utils;

import java.util.Arrays;
import java.util.function.Supplier;

public class ConfigLUT {
    private final Supplier<double[]> xGrid;
    private final Supplier<double[]> yGrid;
    private final Supplier<double[][]> values;

    private double[] lastX;
    private double[] lastY;
    private double[][] lastValues;
    private BilinearLUT lut;
    private String error = null;

    public ConfigLUT(Supplier<double[]> xGrid, Supplier<double[]> yGrid, Supplier<double[][]> values) {
        this.xGrid = xGrid;
        this.yGrid = yGrid;
        this.values = values;
        refresh();
        if (lut == null) throw new IllegalArgumentException(error);
    }

    public double get(double x, double y) {
        refresh();
        return lut.get(x, y);
    }

    public double[] gradient(double x, double y) {
        refresh();
        return lut.gradient(x, y);
    }

    public String getError() {
        return error;
    }

    private void refresh() {
        double[] x = xGrid.get();
        double[] y = yGrid.get();
        double[][] v = values.get();
        if (lut != null && Arrays.equals(x, lastX) && Arrays.equals(y, lastY) && Arrays.deepEquals(v, lastValues)) {
            return;
        }
        try {
            lut = new BilinearLUT(x, y, v);
            error = null;
        } catch (IllegalArgumentException | NullPointerException | ArrayIndexOutOfBoundsException e) {
            error = String.valueOf(e.getMessage());
        }
        lastX = x == null ? null : x.clone();
        lastY = y == null ? null : y.clone();
        lastValues = deepCopy(v);
    }

    private static double[][] deepCopy(double[][] v) {
        if (v == null) return null;
        double[][] copy = new double[v.length][];
        for (int i = 0; i < v.length; i++) copy[i] = v[i] == null ? null : v[i].clone();
        return copy;
    }
}
