package org.firstinspires.ftc.teamcode.dihbot.utils;

import java.util.Arrays;

public class MedianFilter {
    private double[] buffer = new double[0];
    private int count = 0;
    private int next = 0;

    public double update(double value, int size) {
        size = Math.max(1, size);
        if (buffer.length != size) {
            buffer = new double[size];
            count = 0;
            next = 0;
        }

        buffer[next] = value;
        next = (next + 1) % size;
        if (count < size) count++;

        double[] sorted = Arrays.copyOf(buffer, count);
        Arrays.sort(sorted);
        return count % 2 == 1
                ? sorted[count / 2]
                : (sorted[count / 2 - 1] + sorted[count / 2]) / 2;
    }
}
