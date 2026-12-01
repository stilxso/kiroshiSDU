package org.firstinspires.ftc.teamcode.dihbot.utils;

public class BilinearLUT {
    private final double[] xGrid;
    private final double[] yGrid;
    private final double[][] values;

    public BilinearLUT(double[] xGrid, double[] yGrid, double[][] values) {
        checkGrid("xGrid", xGrid);
        checkGrid("yGrid", yGrid);
        if (values.length != xGrid.length)
            throw new IllegalArgumentException("values has " + values.length + " rows, xGrid has " + xGrid.length);
        for (int i = 0; i < values.length; i++) {
            if (values[i].length != yGrid.length)
                throw new IllegalArgumentException("values[" + i + "] has " + values[i].length + " columns, yGrid has " + yGrid.length);
        }

        this.xGrid = xGrid.clone();
        this.yGrid = yGrid.clone();
        this.values = new double[values.length][];
        for (int i = 0; i < values.length; i++) this.values[i] = values[i].clone();
    }

    public double get(double x, double y) {
        x = clamp(x, xGrid);
        y = clamp(y, yGrid);
        int i = cell(xGrid, x);
        int j = cell(yGrid, y);

        double t = (x - xGrid[i]) / (xGrid[i + 1] - xGrid[i]);
        double u = (y - yGrid[j]) / (yGrid[j + 1] - yGrid[j]);

        return (1 - t) * (1 - u) * values[i][j]
                + t * (1 - u) * values[i + 1][j]
                + (1 - t) * u * values[i][j + 1]
                + t * u * values[i + 1][j + 1];
    }

    public double[] gradient(double x, double y) {
        boolean xOut = x < xGrid[0] || x > xGrid[xGrid.length - 1];
        boolean yOut = y < yGrid[0] || y > yGrid[yGrid.length - 1];
        x = clamp(x, xGrid);
        y = clamp(y, yGrid);
        int i = cell(xGrid, x);
        int j = cell(yGrid, y);

        double dx = xGrid[i + 1] - xGrid[i];
        double dy = yGrid[j + 1] - yGrid[j];
        double t = (x - xGrid[i]) / dx;
        double u = (y - yGrid[j]) / dy;

        double v00 = values[i][j], v10 = values[i + 1][j];
        double v01 = values[i][j + 1], v11 = values[i + 1][j + 1];

        double gx = xOut ? 0 : ((1 - u) * (v10 - v00) + u * (v11 - v01)) / dx;
        double gy = yOut ? 0 : ((1 - t) * (v01 - v00) + t * (v11 - v10)) / dy;
        return new double[]{gx, gy};
    }

    private static int cell(double[] grid, double v) {
        int lo = 0, hi = grid.length - 2;
        while (lo < hi) {
            int mid = (lo + hi + 1) >>> 1;
            if (grid[mid] <= v) lo = mid;
            else hi = mid - 1;
        }
        return lo;
    }

    private static double clamp(double v, double[] grid) {
        return Math.max(grid[0], Math.min(grid[grid.length - 1], v));
    }

    private static void checkGrid(String name, double[] grid) {
        if (grid.length < 2)
            throw new IllegalArgumentException(name + " needs at least 2 points");
        for (int i = 1; i < grid.length; i++) {
            if (!(grid[i] > grid[i - 1]))
                throw new IllegalArgumentException(name + " must be strictly increasing (index " + i + ")");
        }
    }
}
